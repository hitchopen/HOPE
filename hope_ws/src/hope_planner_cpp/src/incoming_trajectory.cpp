#include "hope_planner_cpp/incoming_trajectory.hpp"
#include "hope_planner_cpp/adaptive_flight_commit.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace hope_planner_cpp {
namespace {

template <typename T, std::size_t Capacity>
void append_bounded(
    std::array<T, Capacity>& values,
    std::size_t& count,
    std::size_t limit,
    const T& value) noexcept {
  limit = std::clamp<std::size_t>(limit, 1, Capacity);
  if (count >= limit) {
    std::move(values.begin() + 1, values.begin() + static_cast<std::ptrdiff_t>(count),
              values.begin());
    --count;
  }
  values[count++] = value;
}

}  // namespace

const char* incoming_phase_name(IncomingPhase phase) noexcept {
  switch (phase) {
    case IncomingPhase::kSeekIncoming: return "seek_incoming";
    case IncomingPhase::kCollectIncoming: return "collect_incoming";
    case IncomingPhase::kWaitCommit: return "wait_commit";
    case IncomingPhase::kWaitOutgoing: return "wait_outgoing";
    case IncomingPhase::kWaitOpponentReturn: return "wait_opponent_return";
  }
  return "unknown";
}

IncomingTrajectory::IncomingTrajectory(IncomingTrajectoryConfig config,
                                       CommitPredictionConfig prediction)
    : config_(std::move(config)) {
  config_.estimator_window_s = std::max(0.02, config_.estimator_window_s);
  config_.commit_delay_s = std::max(0.0, config_.commit_delay_s);
  config_.opponent_side_margin_m = std::max(0.0, config_.opponent_side_margin_m);
  config_.incoming_speed_threshold_mps =
      std::max(0.01, config_.incoming_speed_threshold_mps);
  config_.outgoing_speed_threshold_mps =
      std::max(0.01, config_.outgoing_speed_threshold_mps);
  config_.source_gap_reset_s = std::max(0.02, config_.source_gap_reset_s);
  config_.direction_fit_samples = std::clamp<std::size_t>(
      config_.direction_fit_samples, 3, kMaxEstimatorSamples);
  config_.direction_confirmations = std::clamp<std::size_t>(
      config_.direction_confirmations, 1, 8);
  config_.pre_roll_samples = std::clamp<std::size_t>(
      config_.pre_roll_samples,
      config_.direction_fit_samples + config_.direction_confirmations,
      kMaxEstimatorSamples);
  post_bounce_prior_ = prediction.estimator.post_bounce_prior_enabled;
  if (config_.adaptive.enabled) {
    prediction.estimator.window_s = config_.estimator_window_s;
    prediction.estimator.max_sample_gap_s = config_.estimator_max_sample_gap_s;
    adaptive_commit_ = std::make_unique<AdaptiveFlightCommit>(config_.adaptive, prediction);
  }
  if (config_.carried_spin.enabled) {
    config_.carried_spin.net_x = config_.net_x;
    prediction.estimator.window_s = config_.estimator_window_s;
    prediction.estimator.max_sample_gap_s = config_.estimator_max_sample_gap_s;
    first_bounce_ = std::make_unique<FirstBounceSpin>(prediction.observed_physics,
        prediction.estimator, prediction.spin_estimator, config_.carried_spin);
  }
  if (config_.flight_spin.enabled) {
    config_.flight_spin.net_x = config_.net_x;
    flight_spin_ = std::make_unique<FlightSpin>(prediction.observed_physics, config_.flight_spin);
  }
  if (config_.own_bounce_spin.enabled) {
    config_.own_bounce_spin.net_x = config_.net_x;
    prediction.estimator.window_s = config_.estimator_window_s;
    prediction.estimator.max_sample_gap_s = config_.estimator_max_sample_gap_s;
    own_bounce_ = std::make_unique<OwnBounceSpin>(prediction.observed_physics,
        prediction.estimator, prediction.spin_estimator, config_.own_bounce_spin);
  }
}

IncomingTrajectory::~IncomingTrajectory() = default;

unsigned IncomingTrajectory::feature_mask() const noexcept {
  return (config_.commit_gate_x > config_.net_x ? 1U : 0U)
      | (config_.adaptive.stream_period_s > 0.0 ? 2U : 0U)
      | (config_.carried_spin.enabled ? 4U : 0U) | (config_.flight_spin.enabled ? 8U : 0U)
      | (config_.own_bounce_spin.enabled ? 16U : 0U) | (post_bounce_prior_ ? 32U : 0U);
}

void IncomingTrajectory::queue_features(IncomingTrajectoryConfig config, CommitPredictionConfig prediction) {
  pending_features_ = std::make_unique<IncomingTrajectory>(std::move(config), std::move(prediction));
  if (phase_ != IncomingPhase::kCollectIncoming && phase_ != IncomingPhase::kWaitCommit)
    adopt_features();
}

void IncomingTrajectory::adopt_features() noexcept {
  if (!pending_features_) return;
  config_ = pending_features_->config_;
  post_bounce_prior_ = pending_features_->post_bounce_prior_;
  adaptive_commit_.swap(pending_features_->adaptive_commit_);
  first_bounce_.swap(pending_features_->first_bounce_);
  flight_spin_.swap(pending_features_->flight_spin_);
  own_bounce_.swap(pending_features_->own_bounce_);
  pending_features_.reset();
}

void IncomingTrajectory::set_prediction_x_hit(double x_hit) noexcept {
  if (pending_features_) pending_features_->set_prediction_x_hit(x_hit);
  if (adaptive_commit_) adaptive_commit_->set_x_hit(x_hit);
}

IncomingTrajectoryUpdate IncomingTrajectory::poll(double wall_time_s) noexcept {
  IncomingTrajectoryUpdate update;
  TrajectorySnapshot selected;
  if (phase_ == IncomingPhase::kWaitCommit && adaptive_commit_) {
    if (adaptive_commit_->poll(wall_time_s, selected)) {
      finish_snapshot(std::move(selected), update);
    } else if (adaptive_commit_->stream_finished()) {
      adaptive_commit_->reset();
      leave_flight();
    }
  }
  return update;
}

void IncomingTrajectory::reset_phase(bool keep_epoch) noexcept {
  adopt_features();
  if (adaptive_commit_) adaptive_commit_->reset();
  if (first_bounce_) first_bounce_->reset();
  if (flight_spin_) flight_spin_->reset();
  if (own_bounce_) own_bounce_->reset();
  phase_ = IncomingPhase::kSeekIncoming;
  pre_roll_count_ = 0;
  history_count_ = 0;
  incoming_confirmations_ = 0;
  outgoing_confirmations_ = 0;
  last_source_time_s_ = -std::numeric_limits<double>::infinity();
  net_cross_source_time_s_ = std::numeric_limits<double>::quiet_NaN();
  commit_source_time_s_ = std::numeric_limits<double>::quiet_NaN();
  current_segment_start_source_time_s_ =
      std::numeric_limits<double>::quiet_NaN();
  current_boundary_reason_ = "none";
  seek_after_source_reset_ = true;
  if (!keep_epoch) {
    trajectory_epoch_ = 0;
    snapshot_sequence_ = 0;
    previous_segment_last_source_time_s_ =
        std::numeric_limits<double>::quiet_NaN();
  }
}

void IncomingTrajectory::append_pre_roll(const BallSample& sample) noexcept {
  append_bounded(pre_roll_, pre_roll_count_, config_.pre_roll_samples, sample);
}

void IncomingTrajectory::append_history(const BallSample& sample) noexcept {
  if (history_count_ > 0 && config_.estimator_max_sample_gap_s > 0.0 &&
      sample.source_time_s - history_[history_count_ - 1].source_time_s >
          config_.estimator_max_sample_gap_s) {
    history_count_ = 0;
  }
  append_bounded(history_, history_count_, kMaxEstimatorSamples, sample);
  trim_history();
}

void IncomingTrajectory::trim_history() noexcept {
  if (history_count_ < 2) return;
  const double cutoff = history_[history_count_ - 1].source_time_s -
      config_.estimator_window_s;
  std::size_t first = 0;
  while (first + 1 < history_count_ && history_[first].source_time_s < cutoff) {
    ++first;
  }
  if (first == 0) return;
  std::move(
      history_.begin() + static_cast<std::ptrdiff_t>(first),
      history_.begin() + static_cast<std::ptrdiff_t>(history_count_),
      history_.begin());
  history_count_ -= first;
}

double IncomingTrajectory::direction_slope_mps() const noexcept {
  if (pre_roll_count_ < config_.direction_fit_samples) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  const std::size_t first = pre_roll_count_ - config_.direction_fit_samples;
  const double origin = pre_roll_[first].source_time_s;
  double mean_t = 0.0;
  double mean_x = 0.0;
  for (std::size_t i = first; i < pre_roll_count_; ++i) {
    mean_t += pre_roll_[i].source_time_s - origin;
    mean_x += pre_roll_[i].position.x();
  }
  const double count = static_cast<double>(config_.direction_fit_samples);
  mean_t /= count;
  mean_x /= count;
  double covariance = 0.0;
  double variance = 0.0;
  for (std::size_t i = first; i < pre_roll_count_; ++i) {
    const double dt = pre_roll_[i].source_time_s - origin - mean_t;
    covariance += dt * (pre_roll_[i].position.x() - mean_x);
    variance += dt * dt;
  }
  return variance > 1.0e-12
      ? covariance / variance
      : std::numeric_limits<double>::quiet_NaN();
}

bool IncomingTrajectory::opponent_side_visible() const noexcept {
  const double minimum_x = config_.net_x + config_.opponent_side_margin_m;
  for (std::size_t i = 0; i < pre_roll_count_; ++i) {
    if (pre_roll_[i].position.x() >= minimum_x) return true;
  }
  return false;
}

void IncomingTrajectory::update_direction_confirmations(double slope_mps) noexcept {
  if (std::isfinite(slope_mps) &&
      slope_mps <= -config_.incoming_speed_threshold_mps) {
    ++incoming_confirmations_;
  } else {
    incoming_confirmations_ = 0;
  }
  if (std::isfinite(slope_mps) &&
      slope_mps >= config_.outgoing_speed_threshold_mps) {
    ++outgoing_confirmations_;
  } else {
    outgoing_confirmations_ = 0;
  }
}

std::size_t IncomingTrajectory::incoming_boundary_index() const noexcept {
  if (pre_roll_count_ == 0) return 0;
  std::size_t maximum_index = 0;
  double maximum_x = pre_roll_[0].position.x();
  for (std::size_t i = 1; i < pre_roll_count_; ++i) {
    if (pre_roll_[i].position.x() >= maximum_x) {
      maximum_x = pre_roll_[i].position.x();
      maximum_index = i;
    }
  }
  return maximum_index;
}

void IncomingTrajectory::start_incoming(
    const char* reason,
    IncomingTrajectoryUpdate& update) noexcept {
  adopt_features();
  if (adaptive_commit_) adaptive_commit_->reset();
  if (first_bounce_) first_bounce_->reset();
  if (flight_spin_) flight_spin_->reset();
  if (own_bounce_) own_bounce_->reset();
  stream_revision_ = 0;
  const std::size_t boundary = incoming_boundary_index();
  history_count_ = 0;
  net_cross_source_time_s_ = std::numeric_limits<double>::quiet_NaN();
  commit_source_time_s_ = std::numeric_limits<double>::quiet_NaN();
  current_boundary_reason_ = reason;
  current_segment_start_source_time_s_ = pre_roll_count_ > 0
      ? pre_roll_[boundary].source_time_s
      : std::numeric_limits<double>::quiet_NaN();
  ++trajectory_epoch_;
  phase_ = IncomingPhase::kCollectIncoming;
  incoming_confirmations_ = 0;
  outgoing_confirmations_ = 0;
  seek_after_source_reset_ = false;
  update.incoming_started = true;
  for (std::size_t i = boundary; i < pre_roll_count_; ++i) {
    collect_sample(pre_roll_[i], update);
    if (update.snapshot_ready) break;
  }
}

void IncomingTrajectory::collect_sample(
    const BallSample& sample,
    IncomingTrajectoryUpdate& update) noexcept {
  if (history_count_ > 0 &&
      sample.source_time_s <= history_[history_count_ - 1].source_time_s) {
    return;
  }
  const bool gated = std::isfinite(config_.commit_gate_x);
  const double gate_x = gated ? config_.commit_gate_x : config_.net_x;
  const bool crossing = history_count_ > 0 && sample.position.x() <= gate_x &&
      (gated || history_[history_count_ - 1].position.x() > gate_x);
  if (crossing && phase_ == IncomingPhase::kCollectIncoming) {
    const BallSample& previous = history_[history_count_ - 1];
    const double denominator = previous.position.x() - sample.position.x();
    const double fraction = denominator > 1.0e-12
        ? std::clamp(
              (previous.position.x() - gate_x) / denominator,
              0.0, 1.0)
        : 1.0;
    net_cross_source_time_s_ = previous.source_time_s +
        fraction * (sample.source_time_s - previous.source_time_s);
    commit_source_time_s_ = net_cross_source_time_s_ + config_.commit_delay_s;
    phase_ = IncomingPhase::kWaitCommit;
    update.net_crossed = true;
  }
  append_history(sample);
  if (first_bounce_) first_bounce_->push(sample);
  if (flight_spin_) flight_spin_->push(sample);
  if (own_bounce_) own_bounce_->push(sample);
  if (phase_ == IncomingPhase::kWaitCommit && adaptive_commit_) {
    TrajectorySnapshot selected;
    const double now_s = sample.receipt_wall_ns > 0
        ? std::max(sample.source_time_s, static_cast<double>(sample.receipt_wall_ns) * 1e-9)
        : sample.source_time_s;
    if (adaptive_commit_->consider(candidate_snapshot(), now_s, selected)) {
      finish_snapshot(std::move(selected), update);
    } else if (adaptive_commit_->stream_finished()) {
      adaptive_commit_->reset();
      leave_flight();
    }
    return;
  }
  if (phase_ == IncomingPhase::kWaitCommit &&
      std::isfinite(commit_source_time_s_) &&
      sample.source_time_s + 1.0e-12 >= commit_source_time_s_) {
    make_snapshot(update);
  }
}

TrajectorySnapshot IncomingTrajectory::candidate_snapshot() const noexcept {
  TrajectorySnapshot snapshot;
  snapshot.sample_count = history_count_;
  std::copy_n(history_.begin(), history_count_, snapshot.samples.begin());
  snapshot.trajectory_epoch = trajectory_epoch_;
  snapshot.snapshot_sequence = snapshot_sequence_ + 1;
  snapshot.segment_start_source_time_s = current_segment_start_source_time_s_;
  snapshot.previous_segment_last_source_time_s =
      previous_segment_last_source_time_s_;
  snapshot.segment_boundary_reason = current_boundary_reason_;
  snapshot.one_shot.commit_due = true;
  snapshot.one_shot.flight_sequence = trajectory_epoch_;
  snapshot.one_shot.net_cross_source_time_s = net_cross_source_time_s_;
  snapshot.one_shot.commit_source_time_s = commit_source_time_s_;
  if (first_bounce_)
    snapshot.sender_bounce_source_time_s = first_bounce_->sender_bounce_source_time_s();
  if (first_bounce_ && first_bounce_->valid()) {
    snapshot.carried_spin.valid = true;
    snapshot.carried_spin.omega_rad_s = first_bounce_->omega_rad_s();
    snapshot.carried_spin.bounce_source_time_s = first_bounce_->bounce_source_time_s();
  }
  // No bounce measured: the top spin fitted to the flight stands in. It has no
  // contact time, so a table contact the state fit reports supersedes it. The
  // single-flight fit of this packetizer reports none for the bounce on our
  // half (it starts again after it), so there the spin fitted before the bounce
  // goes on to the strike: see FutureContactPredictor::predict.
  if (!snapshot.carried_spin.valid && flight_spin_ && flight_spin_->valid()) {
    snapshot.carried_spin.valid = true;
    snapshot.carried_spin.flight_only = true;
    snapshot.carried_spin.omega_rad_s = flight_spin_->omega_rad_s();
  }
  // The bounce on our half has been measured: from here on the ball has the spin
  // it came with (as far as one was found) plus what that contact gave it, and
  // the samples are those of the flight after it.
  if (own_bounce_ && own_bounce_->valid()) {
    const Vec3 before = snapshot.carried_spin.valid ? snapshot.carried_spin.omega_rad_s : Vec3::Zero();
    snapshot.carried_spin = CarriedSpin{};
    snapshot.carried_spin.valid = true;
    snapshot.carried_spin.own_bounce = true;
    snapshot.carried_spin.omega_rad_s = own_bounce_->omega_rad_s(before);
  }
  return snapshot;
}

void IncomingTrajectory::make_snapshot(IncomingTrajectoryUpdate& update) noexcept {
  finish_snapshot(candidate_snapshot(), update);
}

void IncomingTrajectory::finish_snapshot(
    TrajectorySnapshot snapshot, IncomingTrajectoryUpdate& update) noexcept {
  snapshot.snapshot_sequence = ++snapshot_sequence_;
  const bool streaming = adaptive_commit_ && adaptive_commit_->streaming();
  // A revision is its own packet of the same trajectory epoch: the epoch is the flight,
  // the bits above 40 number the revision (the first packet is unchanged).
  if (streaming && stream_revision_ > 0)
    snapshot.one_shot.flight_sequence = trajectory_epoch_ | (stream_revision_ << 40);
  update.snapshot = std::move(snapshot);
  update.snapshot_ready = true;
  if (streaming) {
    ++stream_revision_;  // keep collecting this flight: revisions follow
    return;
  }
  leave_flight();
}

void IncomingTrajectory::leave_flight() noexcept {
  if (history_count_ > 0) {
    previous_segment_last_source_time_s_ =
        history_[history_count_ - 1].source_time_s;
  }
  history_count_ = 0;
  stream_revision_ = 0;
  phase_ = IncomingPhase::kWaitOutgoing;
  incoming_confirmations_ = 0;
  outgoing_confirmations_ = 0;
}

IncomingTrajectoryUpdate IncomingTrajectory::observe(
    const BallSample& sample) noexcept {
  IncomingTrajectoryUpdate update;
  if (!std::isfinite(sample.source_time_s) || !sample.position.allFinite()) {
    return update;
  }

  if (std::isfinite(last_source_time_s_)) {
    const double gap = sample.source_time_s - last_source_time_s_;
    if (gap <= 0.0 || gap > config_.source_gap_reset_s) {
      reset_phase(true);
      update.source_epoch_reset = true;
    }
  }
  last_source_time_s_ = sample.source_time_s;
  append_pre_roll(sample);
  const double slope = direction_slope_mps();
  update_direction_confirmations(slope);

  if (phase_ == IncomingPhase::kSeekIncoming) {
    if (incoming_confirmations_ >= config_.direction_confirmations &&
        opponent_side_visible()) {
      start_incoming(
          seek_after_source_reset_ ? "source_epoch_incoming" : "initial_incoming",
          update);
    }
    return update;
  }

  if (phase_ == IncomingPhase::kCollectIncoming) {
    // A stable +X flight that has reached the opponent side is positive
    // evidence that an uncommitted incoming candidate was not the current
    // return. This is intentionally not a timeout and cannot rearm a missed
    // ball that keeps moving toward the robot.
    if (outgoing_confirmations_ >= config_.direction_confirmations &&
        sample.position.x() >= config_.net_x + config_.opponent_side_margin_m) {
      history_count_ = 0;
      net_cross_source_time_s_ = std::numeric_limits<double>::quiet_NaN();
      commit_source_time_s_ = std::numeric_limits<double>::quiet_NaN();
      phase_ = IncomingPhase::kWaitOpponentReturn;
      incoming_confirmations_ = 0;
      return update;
    }
    collect_sample(sample, update);
    return update;
  }

  if (phase_ == IncomingPhase::kWaitCommit) {
    // A net/table reversal can occur inside the post-net collection window.
    // The older, incoming part of that window can still fit a negative VX,
    // producing a phantom long-TTS swing that occupies the real next return.
    // Cancel only on the same confirmed +X evidence used for flight re-arming;
    // do not extrapolate this candidate after it has visibly turned away.
    if (outgoing_confirmations_ >= config_.direction_confirmations) {
      if (adaptive_commit_) adaptive_commit_->reset();
      history_count_ = 0;
      net_cross_source_time_s_ = std::numeric_limits<double>::quiet_NaN();
      commit_source_time_s_ = std::numeric_limits<double>::quiet_NaN();
      phase_ = sample.position.x() >=
              config_.net_x + config_.opponent_side_margin_m
          ? IncomingPhase::kWaitOpponentReturn : IncomingPhase::kWaitOutgoing;
      incoming_confirmations_ = 0;
      outgoing_confirmations_ = 0;
      update.incoming_cancelled = true;
      return update;
    }
    collect_sample(sample, update);
    return update;
  }

  if (phase_ == IncomingPhase::kWaitOutgoing) {
    if (outgoing_confirmations_ >= config_.direction_confirmations &&
        sample.position.x() >= config_.net_x + config_.opponent_side_margin_m) {
      phase_ = IncomingPhase::kWaitOpponentReturn;
      incoming_confirmations_ = 0;
    }
    return update;
  }

  if (phase_ == IncomingPhase::kWaitOpponentReturn &&
      incoming_confirmations_ >= config_.direction_confirmations &&
      opponent_side_visible()) {
    start_incoming("opponent_turnaround", update);
  }
  return update;
}

bool LatestSnapshotMailbox::publish(
    const TrajectorySnapshot& snapshot) noexcept {
  bool replaced = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    replaced = has_pending_;
    pending_ = snapshot;
    has_pending_ = true;
  }
  published_.fetch_add(1, std::memory_order_relaxed);
  if (replaced) superseded_.fetch_add(1, std::memory_order_relaxed);
  return replaced;
}

bool LatestSnapshotMailbox::try_take(TrajectorySnapshot& snapshot) noexcept {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!has_pending_) return false;
    snapshot = pending_;
    has_pending_ = false;
  }
  consumed_.fetch_add(1, std::memory_order_relaxed);
  return true;
}

bool LatestSnapshotMailbox::has_pending() const noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  return has_pending_;
}

}  // namespace hope_planner_cpp
