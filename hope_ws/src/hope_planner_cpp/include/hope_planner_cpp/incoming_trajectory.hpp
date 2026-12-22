#pragma once

#include "hope_planner_cpp/post_net_one_shot.hpp"
#include "hope_planner_cpp/types.hpp"
#include "hope_planner_cpp/adaptive_commit_config.hpp"
#include "hope_planner_cpp/first_bounce_spin.hpp"
#include "hope_planner_cpp/flight_spin.hpp"
#include "hope_planner_cpp/own_bounce_spin.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <mutex>
#include <memory>

namespace hope_planner_cpp {

class AdaptiveFlightCommit;

enum class IncomingPhase : std::uint8_t {
  kSeekIncoming = 0,
  kCollectIncoming = 1,
  kWaitCommit = 2,
  kWaitOutgoing = 3,
  kWaitOpponentReturn = 4,
};

const char* incoming_phase_name(IncomingPhase phase) noexcept;

struct IncomingTrajectoryConfig {
  double net_x = 1.37;
  // Where a commit may first be considered, if not at the net (NaN = net_x). A fast
  // ball needs 0.22-0.30 s from the net to the strike plane: gated at the net it can
  // never get the 0.405 s reserve. With a finite gate the flight is eligible as soon
  // as it is inside it (a ball first seen inside passes at once); net_x keeps deciding
  // what the opponent's side is. The hit-deadline clock is unchanged, so slow balls
  // are committed exactly when they were.
  double commit_gate_x = std::numeric_limits<double>::quiet_NaN();
  double estimator_window_s = 0.18;
  double estimator_max_sample_gap_s = 0.0;
  double commit_delay_s = 0.05;
  double opponent_side_margin_m = 0.05;
  double incoming_speed_threshold_mps = 0.25;
  double outgoing_speed_threshold_mps = 0.25;
  double source_gap_reset_s = 0.25;
  std::size_t direction_fit_samples = 4;
  std::size_t direction_confirmations = 2;
  std::size_t pre_roll_samples = 24;
  AdaptiveCommitConfig adaptive;
  // The spin a served ball gets at its bounce on the sender's half, carried
  // into the prediction of the bounce on our half (first_bounce_spin.hpp).
  // Disabled = unchanged. net_x is copied from above.
  CarriedSpinConfig carried_spin;
  // Top / back spin fitted to the bend of the incoming flight (flight_spin.hpp),
  // carried into the prediction the same way when no first-bounce spin was
  // measured. Disabled = unchanged. net_x is copied from above.
  FlightSpinConfig flight_spin;
  // The spin the ball leaves OUR half with, measured from the velocity change at
  // that bounce (own_bounce_spin.hpp) and given to the fit and the prediction of
  // the flight after it. Disabled = unchanged. net_x is copied from above.
  OwnBounceSpinConfig own_bounce_spin;
};

// Immutable, source-time-causal input to the one-shot solver. The callback
// freezes it once at the fixed boundary, or at the adaptive pre-swing commit.
// The solver never observes samples that arrived after that boundary.
struct TrajectorySnapshot {
  std::array<BallSample, kMaxEstimatorSamples> samples{};
  std::size_t sample_count = 0;
  std::uint64_t trajectory_epoch = 0;
  std::uint64_t snapshot_sequence = 0;
  double segment_start_source_time_s =
      std::numeric_limits<double>::quiet_NaN();
  double previous_segment_last_source_time_s =
      std::numeric_limits<double>::quiet_NaN();
  std::string segment_boundary_reason = "none";
  PostNetOneShotEvent one_shot;
  FlightPacketMetadata packet;
  std::string commit_reason = "fixed_post_net";
  // Spin measured at the bounce on the sender's half, if there was one.
  CarriedSpin carried_spin;
  // A table contact on the sender's half seen in this flight (NaN: none). The
  // deadline estimator follows one contact per flight, which must be ours: it
  // is fed the samples after this one only.
  double sender_bounce_source_time_s = std::numeric_limits<double>::quiet_NaN();

  const BallSample* latest_sample() const noexcept {
    return sample_count == 0 ? nullptr : &samples[sample_count - 1];
  }
};

struct IncomingTrajectoryUpdate {
  bool source_epoch_reset = false;
  bool incoming_started = false;
  bool net_crossed = false;
  bool incoming_cancelled = false;
  bool snapshot_ready = false;
  TrajectorySnapshot snapshot;
};

// Callback-owned flight segmenter. Ignored outgoing samples are retained only
// in a small pre-roll used to identify the opponent-side X turnaround. They
// never enter the estimator history. An incoming segment stays latched through
// direction noise; only stable +X motion on the opponent side can abandon an
// uncommitted candidate before its net crossing. After crossing, confirmed
// outgoing motion cancels a candidate that has not yet reached its commit
// boundary, including reversals that are still on our side of the net.
class IncomingTrajectory {
 public:
  explicit IncomingTrajectory(IncomingTrajectoryConfig config,
                              CommitPredictionConfig prediction = {});
  ~IncomingTrajectory();

  IncomingTrajectoryUpdate observe(const BallSample& sample) noexcept;
  IncomingTrajectoryUpdate poll(double wall_time_s) noexcept;
  void set_prediction_x_hit(double x_hit) noexcept;
  void queue_features(IncomingTrajectoryConfig config, CommitPredictionConfig prediction);
  unsigned feature_mask() const noexcept;
  void reset_phase(bool keep_epoch = true) noexcept;

  IncomingPhase phase() const noexcept { return phase_; }
  std::uint64_t trajectory_epoch() const noexcept { return trajectory_epoch_; }
  std::uint64_t snapshot_count() const noexcept { return snapshot_sequence_; }
  std::size_t retained_samples() const noexcept { return history_count_; }

 private:
  void append_pre_roll(const BallSample& sample) noexcept;
  void append_history(const BallSample& sample) noexcept;
  void trim_history() noexcept;
  double direction_slope_mps() const noexcept;
  bool opponent_side_visible() const noexcept;
  void update_direction_confirmations(double slope_mps) noexcept;
  std::size_t incoming_boundary_index() const noexcept;
  void start_incoming(
      const char* reason,
      IncomingTrajectoryUpdate& update) noexcept;
  void collect_sample(
      const BallSample& sample,
      IncomingTrajectoryUpdate& update) noexcept;
  void make_snapshot(IncomingTrajectoryUpdate& update) noexcept;
  TrajectorySnapshot candidate_snapshot() const noexcept;
  void finish_snapshot(TrajectorySnapshot snapshot, IncomingTrajectoryUpdate& update) noexcept;
  void leave_flight() noexcept;

  void adopt_features() noexcept;
  std::unique_ptr<IncomingTrajectory> pending_features_;
  // CommitPredictionConfig::estimator.post_bounce_prior_enabled of the estimators in use.
  bool post_bounce_prior_ = false;
  IncomingTrajectoryConfig config_;
  std::unique_ptr<AdaptiveFlightCommit> adaptive_commit_;
  std::unique_ptr<FirstBounceSpin> first_bounce_;
  std::unique_ptr<FlightSpin> flight_spin_;
  std::unique_ptr<OwnBounceSpin> own_bounce_;
  IncomingPhase phase_ = IncomingPhase::kSeekIncoming;
  std::array<BallSample, kMaxEstimatorSamples> pre_roll_{};
  std::size_t pre_roll_count_ = 0;
  std::array<BallSample, kMaxEstimatorSamples> history_{};
  std::size_t history_count_ = 0;
  std::size_t incoming_confirmations_ = 0;
  std::size_t outgoing_confirmations_ = 0;
  std::uint64_t trajectory_epoch_ = 0;
  std::uint64_t snapshot_sequence_ = 0;
  std::uint64_t stream_revision_ = 0;  // revisions of the committed flight sent so far
  double last_source_time_s_ =
      -std::numeric_limits<double>::infinity();
  double net_cross_source_time_s_ =
      std::numeric_limits<double>::quiet_NaN();
  double commit_source_time_s_ =
      std::numeric_limits<double>::quiet_NaN();
  double current_segment_start_source_time_s_ =
      std::numeric_limits<double>::quiet_NaN();
  double previous_segment_last_source_time_s_ =
      std::numeric_limits<double>::quiet_NaN();
  const char* current_boundary_reason_ = "none";
  bool seek_after_source_reset_ = false;
};

// One pending immutable solve, latest flight wins. Publishing a newer flight
// replaces an older pending snapshot instead of rejecting the newest data.
class LatestSnapshotMailbox {
 public:
  bool publish(const TrajectorySnapshot& snapshot) noexcept;
  bool try_take(TrajectorySnapshot& snapshot) noexcept;
  bool has_pending() const noexcept;

  std::uint64_t published() const noexcept { return published_.load(); }
  std::uint64_t consumed() const noexcept { return consumed_.load(); }
  std::uint64_t superseded() const noexcept { return superseded_.load(); }

 private:
  mutable std::mutex mutex_;
  TrajectorySnapshot pending_;
  bool has_pending_ = false;
  std::atomic<std::uint64_t> published_{0};
  std::atomic<std::uint64_t> consumed_{0};
  std::atomic<std::uint64_t> superseded_{0};
};

}  // namespace hope_planner_cpp
