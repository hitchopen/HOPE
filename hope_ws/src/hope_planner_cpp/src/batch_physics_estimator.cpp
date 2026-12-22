#include "hope_planner_cpp/batch_physics_estimator.hpp"
#include "hope_planner_cpp/ball_dynamics.hpp"
#include "hope_planner_cpp/spin_estimator.hpp"

#include <Eigen/Cholesky>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace hope_planner_cpp {
namespace {

bool finite_vec(const Vec3& value) noexcept {
  return value.allFinite();
}

}  // namespace

BatchPhysicsEstimator::BatchPhysicsEstimator(
    BallPhysics physics, EstimatorConfig config, SpinEstimatorConfig spin_config)
    : physics_(std::move(physics)), config_(std::move(config)),
      spin_config_(std::move(spin_config)) {
  if (!std::isfinite(config_.spin_min_coherence) ||
      config_.spin_min_coherence < 0.0 || config_.spin_min_coherence > 1.0)
    throw std::invalid_argument("invalid estimator spin coherence");
  config_.window_s = std::max(0.02, config_.window_s);
  if (!std::isfinite(config_.max_sample_gap_s) || config_.max_sample_gap_s < 0.0)
    throw std::invalid_argument("invalid estimator sample gap");
  config_.min_span_s = std::clamp(config_.min_span_s, 0.0, config_.window_s);
  config_.min_samples = std::clamp<std::size_t>(config_.min_samples, 6, kMaxEstimatorSamples);
  config_.huber_delta_m = std::max(1.0e-6, config_.huber_delta_m);
  config_.recency_half_life_s = std::max(0.0, config_.recency_half_life_s);
  config_.robust_iterations = std::clamp(config_.robust_iterations, 1, 6);
  config_.integration_dt_s = std::clamp(config_.integration_dt_s, 1.0e-4, 0.01);
  config_.bounce_min_reversal_m = std::max(0.0, config_.bounce_min_reversal_m);
  config_.bounce_min_excursion_m = std::max(0.0, config_.bounce_min_excursion_m);
  config_.bounce_confirmation_samples = std::clamp<std::size_t>(
      config_.bounce_confirmation_samples, 1, 8);
  config_.bounce_confirmation_max_span_s =
      std::max(0.001, config_.bounce_confirmation_max_span_s);
  config_.bounce_sparse_confirmation_min_span_s =
      std::max(0.0, config_.bounce_sparse_confirmation_min_span_s);
  config_.bounce_sparse_confirmation_excursion_m =
      std::max(config_.bounce_min_excursion_m,
               config_.bounce_sparse_confirmation_excursion_m);
  config_.bounce_refractory_s = std::max(0.0, config_.bounce_refractory_s);
  if (!std::isfinite(config_.post_bounce_min_span_s) ||
      config_.post_bounce_min_span_s < 0.0 ||
      (config_.post_bounce_min_span_s > 0.0 &&
       (config_.post_bounce_min_span_s < 0.02 ||
        config_.post_bounce_min_span_s > config_.window_s)) ||
      !std::isfinite(config_.post_bounce_exclusion_s) ||
      config_.post_bounce_exclusion_s < 0.0) {
    throw std::invalid_argument("invalid post-contact estimator window");
  }
}

void BatchPhysicsEstimator::reset() noexcept {
  sample_count_ = 0;
  free_flight_spin_valid_ = false;
  begin_flight();
}

void BatchPhysicsEstimator::begin_flight() noexcept {
  bounce_index_ = kNoBounceIndex;
  last_bounce_source_time_s_ = -std::numeric_limits<double>::infinity();
  bounce_detected_ = false;
  flight_bounce_seen_ = false;
  post_bounce_only_ = false;
  spin_after_contact_valid_ = false;
}

void BatchPhysicsEstimator::set_spin_after_contact(const Vec3& omega_rad_s) noexcept {
  spin_after_contact_valid_ = omega_rad_s.allFinite();
  if (spin_after_contact_valid_) spin_after_contact_ = omega_rad_s;
}

void BatchPhysicsEstimator::set_free_flight_spin(const Vec3& omega_rad_s) noexcept {
  free_flight_spin_valid_ = omega_rad_s.allFinite();
  if (free_flight_spin_valid_) free_flight_spin_ = omega_rad_s;
}

bool BatchPhysicsEstimator::bounce_transition_active() const noexcept {
  return bounce_index_ != kNoBounceIndex &&
         bounce_index_ + 1 < sample_count_;
}

const BallSample* BatchPhysicsEstimator::latest_sample() const noexcept {
  return sample_count_ == 0 ? nullptr : &samples_[sample_count_ - 1];
}

double BatchPhysicsEstimator::sample_span_s() const noexcept {
  if (sample_count_ < 2) {
    return 0.0;
  }
  return std::max(0.0, samples_[sample_count_ - 1].source_time_s - samples_[0].source_time_s);
}

void BatchPhysicsEstimator::append(const BallSample& sample) noexcept {
  if (sample_count_ == kMaxEstimatorSamples) {
    std::move(samples_.begin() + 1, samples_.end(), samples_.begin());
    --sample_count_;
    if (bounce_index_ == 0) {
      bounce_index_ = kNoBounceIndex;
    } else if (bounce_index_ != kNoBounceIndex) {
      --bounce_index_;
    }
  }
  samples_[sample_count_++] = sample;
}

void BatchPhysicsEstimator::drop_prefix(std::size_t count) noexcept {
  count = std::min(count, sample_count_);
  if (count == 0) {
    return;
  }
  std::move(samples_.begin() + static_cast<std::ptrdiff_t>(count),
            samples_.begin() + static_cast<std::ptrdiff_t>(sample_count_),
            samples_.begin());
  sample_count_ -= count;
  if (bounce_index_ < count) {
    if (flight_bounce_seen_) {
      post_bounce_only_ = true;
    }
    bounce_index_ = kNoBounceIndex;
  } else if (bounce_index_ != kNoBounceIndex) {
    bounce_index_ -= count;
  }
}

void BatchPhysicsEstimator::trim_to_window() noexcept {
  if (sample_count_ < 2) {
    return;
  }
  const double cutoff = samples_[sample_count_ - 1].source_time_s - config_.window_s;
  std::size_t first = 0;
  while (first + 1 < sample_count_ && samples_[first].source_time_s < cutoff) {
    ++first;
  }
  if (first > 0) {
    drop_prefix(first);
  }
  // Once fewer than three pre-contact samples remain, the piecewise seed is
  // underdetermined. By then the retained post-contact segment spans almost
  // the full window, so discard only the obsolete contact marker and fit that
  // outgoing segment directly. This avoids an artificial initial_fit_failed
  // interval without carrying recursive state.
  if (bounce_index_ != kNoBounceIndex && bounce_index_ + 1 < 3) {
    drop_prefix(bounce_index_ + 1);
  }
}

bool BatchPhysicsEstimator::contact_minimum(std::size_t center) const noexcept {
  const double height = samples_[center].position.z();
  if (height <= config_.bounce_contact_band_m ||
      height > config_.bounce_center_z_max_m)
    return height <= config_.bounce_center_z_max_m;
  constexpr std::size_t kSpan = 4;
  const std::size_t first = center > kSpan ? center - kSpan : 0;
  const std::size_t last = std::min(center + kSpan, sample_count_ - 1);
  if (first == center || last == center) return false;
  const auto vertical_speed = [this](std::size_t a, std::size_t b) {
    return (samples_[b].position.z() - samples_[a].position.z()) /
        (samples_[b].source_time_s - samples_[a].source_time_s);
  };
  return vertical_speed(center, last) - vertical_speed(first, center) >=
      config_.bounce_min_speed_change_mps;
}

void BatchPhysicsEstimator::push(const BallSample& sample) noexcept {
  bounce_detected_ = false;
  if (!std::isfinite(sample.source_time_s) || !finite_vec(sample.position)) {
    return;
  }

  if (sample_count_ > 0 &&
      (sample.source_time_s <= samples_[sample_count_ - 1].source_time_s ||
       (config_.max_sample_gap_s > 0.0 &&
        sample.source_time_s - samples_[sample_count_ - 1].source_time_s >
            config_.max_sample_gap_s))) {
    // Never fit across a source epoch or a configured continuity break.
    reset();
  }

  append(sample);
  trim_to_window();

  const std::size_t confirmation = config_.bounce_confirmation_samples;
  // A legal incoming flight contains at most one table contact on the robot
  // side. Keep that contact epoch for the whole flight instead of allowing a
  // later noisy local minimum to switch the model a second time.
  if (!flight_bounce_seen_ && sample_count_ >= confirmation + 2) {
    const std::size_t maximum_post_samples = std::min(
        confirmation, sample_count_ - 1 - confirmation);
    std::size_t confirmed_post_samples = 0;
    for (std::size_t post_samples = 1;
         post_samples <= maximum_post_samples; ++post_samples) {
      const std::size_t center_index = sample_count_ - 1 - post_samples;
      const std::size_t before_index = center_index - confirmation;
      const BallSample& center = samples_[center_index];
      const double center_z = center.position.z();
      const double pre_span_s =
          center.source_time_s - samples_[before_index].source_time_s;
      const double post_span_s =
          samples_[sample_count_ - 1].source_time_s - center.source_time_s;
      bool center_is_window_minimum = true;
      for (std::size_t index = before_index; index < sample_count_; ++index) {
        if (index != center_index && samples_[index].position.z() <= center_z) {
          center_is_window_minimum = false;
          break;
        }
      }
      const double post_excursion_m =
          samples_[sample_count_ - 1].position.z() - center_z;
      const bool dense_confirmation = post_samples >= confirmation;
      const bool sparse_gap_confirmation =
          post_span_s >= config_.bounce_sparse_confirmation_min_span_s &&
          post_excursion_m >= config_.bounce_sparse_confirmation_excursion_m;
      const double since_bounce_s =
          center.source_time_s - last_bounce_source_time_s_;
      const bool center_min =
          (dense_confirmation || sparse_gap_confirmation) &&
          contact_minimum(center_index) &&
          center_is_window_minimum &&
          samples_[center_index - 1].position.z() - center_z >=
              config_.bounce_min_reversal_m &&
          samples_[center_index + 1].position.z() - center_z >=
              config_.bounce_min_reversal_m &&
          samples_[before_index].position.z() - center_z >=
              config_.bounce_min_excursion_m &&
          post_excursion_m >= config_.bounce_min_excursion_m &&
          pre_span_s <= config_.bounce_confirmation_max_span_s &&
          post_span_s <= config_.bounce_confirmation_max_span_s &&
          since_bounce_s >= config_.bounce_refractory_s;
      if (center_min) {
        confirmed_post_samples = post_samples;
        break;
      }
    }
    if (confirmed_post_samples > 0) {
      // Keep the complete causal pre-contact window. A second contact cannot
      // share one six-state fit with the first, so retain only the flight that
      // starts immediately after the previous contact before marking the new
      // split. A normal 360 Hz stream uses five post samples; after a source
      // gap, elapsed time plus a large rise can confirm the same V shape with
      // fewer retained samples. No post-contact warm-up/reset is introduced.
      if (bounce_index_ != kNoBounceIndex) {
        drop_prefix(bounce_index_ + 1);
      }
      // drop_prefix above can shift the just-confirmed center index.
      bounce_index_ = sample_count_ - 1 - confirmed_post_samples;
      last_bounce_source_time_s_ = samples_[bounce_index_].source_time_s;
      bounce_detected_ = true;
      flight_bounce_seen_ = true;
      post_bounce_only_ = false;
    }
  }
}

bool BatchPhysicsEstimator::initial_state(State6& state) const noexcept {
  const std::size_t fit_count = bounce_transition_active()
      ? bounce_index_ + 1
      : sample_count_;
  if (fit_count < 3) {
    return false;
  }
  const double t0 = samples_[0].source_time_s;
  std::array<double, kMaxEstimatorSamples> weights{};
  for (std::size_t i = 0; i < fit_count; ++i) {
    const double age_s =
        samples_[fit_count - 1].source_time_s - samples_[i].source_time_s;
    weights[i] = config_.recency_half_life_s > 0.0
        ? std::exp2(-std::max(0.0, age_s) / config_.recency_half_life_s)
        : 1.0;
  }

  Eigen::Vector2d cx = Eigen::Vector2d::Zero();
  Eigen::Vector2d cy = Eigen::Vector2d::Zero();
  Eigen::Vector3d cz = Eigen::Vector3d::Zero();
  // Robust linear X/Y and quadratic Z provide a deterministic seed for the
  // physical Gauss-Newton fit. This seed is recomputed from the raw window on
  // every solve and carries no recursive state.
  for (int iteration = 0; iteration < 3; ++iteration) {
    Eigen::Matrix2d normal_xy = Eigen::Matrix2d::Zero();
    Eigen::Matrix3d normal_z = Eigen::Matrix3d::Zero();
    Eigen::Vector2d bx = Eigen::Vector2d::Zero();
    Eigen::Vector2d by = Eigen::Vector2d::Zero();
    Eigen::Vector3d bz = Eigen::Vector3d::Zero();
    for (std::size_t i = 0; i < fit_count; ++i) {
      const double t = samples_[i].source_time_s - t0;
      const double t2 = t * t;
      const Eigen::Vector2d row_xy(1.0, t);
      const Eigen::Vector3d row_z(1.0, t, t2);
      const double weight = weights[i];
      normal_xy.noalias() += weight * row_xy * row_xy.transpose();
      normal_z.noalias() += weight * row_z * row_z.transpose();
      bx.noalias() += weight * row_xy * samples_[i].position.x();
      by.noalias() += weight * row_xy * samples_[i].position.y();
      bz.noalias() += weight * row_z * samples_[i].position.z();
    }
    const auto xy_ldlt = normal_xy.ldlt();
    const auto z_ldlt = normal_z.ldlt();
    if (xy_ldlt.info() != Eigen::Success || z_ldlt.info() != Eigen::Success) {
      return false;
    }
    cx = xy_ldlt.solve(bx);
    cy = xy_ldlt.solve(by);
    cz = z_ldlt.solve(bz);
    if (!cx.allFinite() || !cy.allFinite() || !cz.allFinite()) {
      return false;
    }
    if (iteration == 2) {
      break;
    }
    for (std::size_t i = 0; i < fit_count; ++i) {
      const double t = samples_[i].source_time_s - t0;
      const Vec3 fitted(
          cx[0] + cx[1] * t,
          cy[0] + cy[1] * t,
          cz[0] + cz[1] * t + cz[2] * t * t);
      const double residual = (fitted - samples_[i].position).norm();
      const double robust = residual <= config_.huber_delta_m
          ? 1.0
          : config_.huber_delta_m / std::max(residual, 1.0e-12);
      const double age_s =
          samples_[fit_count - 1].source_time_s - samples_[i].source_time_s;
      const double recency = config_.recency_half_life_s > 0.0
          ? std::exp2(-std::max(0.0, age_s) / config_.recency_half_life_s)
          : 1.0;
      weights[i] = robust * recency;
    }
  }
  state << cx[0], cy[0], cz[0], cx[1], cy[1], cz[1];
  return state.allFinite();
}

void BatchPhysicsEstimator::prepare_spin() noexcept {
  pre_spin_ = {}; post_spin_ = {};
  if (!config_.spin_enabled) return;
  SpinEstimator pre(spin_config_), post(spin_config_);
  const bool split = bounce_transition_active();
  const double contact = split ? samples_[bounce_index_].source_time_s : 0.0;
  for (std::size_t i = 0; i < sample_count_; ++i) {
    if (!split || samples_[i].source_time_s < contact - config_.post_bounce_exclusion_s)
      pre.push(samples_[i]);
    if (split && samples_[i].source_time_s > contact + config_.post_bounce_exclusion_s)
      post.push(samples_[i]);
  }
  pre_spin_ = pre.estimate(); post_spin_ = post.estimate();
  for (auto* spin : {&pre_spin_, &post_spin_}) {
    if (!spin->valid || spin->coherence < config_.spin_min_coherence) {
      spin->valid = false;
      spin->omega_rad_s.setZero();
    }
  }
}

bool BatchPhysicsEstimator::propagate(State6& state, double duration_s,
                                      const Vec3& omega) const noexcept {
  if (!state.allFinite() || !std::isfinite(duration_s) || duration_s < 0.0) {
    return false;
  }
  Vec3 p = state.head<3>();
  Vec3 v = state.tail<3>();
  double remaining = duration_s;
  while (remaining > 1.0e-12) {
    const double h = std::min(config_.integration_dt_s, remaining);
    const Vec3 acceleration = ball_acceleration(physics_, v, omega);
    p += v * h + 0.5 * acceleration * h * h;
    v += acceleration * h;
    remaining -= h;
    if (!finite_vec(p) || !finite_vec(v)) {
      return false;
    }
  }
  state.head<3>() = p;
  state.tail<3>() = v;
  return true;
}

bool BatchPhysicsEstimator::apply_table_bounce(State6& state, Vec3& omega) const noexcept {
  if (!state.allFinite()) {
    return false;
  }
  Vec3 velocity = state.tail<3>();
  table_contact(physics_, velocity, omega);
  state.tail<3>() = velocity;
  return state.allFinite();
}

bool BatchPhysicsEstimator::simulate_positions(
    const State6& initial,
    std::array<Vec3, kMaxEstimatorSamples>& positions,
    State6* latest_state, Vec3* latest_spin) const noexcept {
  State6 state = initial;
  Vec3 omega = pre_spin_.omega_rad_s;
  // No spin from the orientation, one free flight in the window, and its spin
  // known from the contact before it.
  if (config_.spin_enabled && !pre_spin_.valid && free_flight_spin_valid_ &&
      !bounce_transition_active()) {
    omega = free_flight_spin_;
  }
  positions[0] = state.head<3>();
  double current_t = samples_[0].source_time_s;
  for (std::size_t i = 1; i < sample_count_; ++i) {
    if (bounce_transition_active() && i == bounce_index_ + 1) {
      contact_velocity_in_ = state.tail<3>();
      if (!apply_table_bounce(state, omega)) return false;
      state.tail<3>() += bounce_velocity_offset_;
      if (post_spin_.valid) omega = post_spin_.omega_rad_s;
      if (!config_.spin_enabled) omega.setZero();
    }
    const double duration = samples_[i].source_time_s - current_t;
    if (!propagate(state, duration, omega)) {
      return false;
    }
    positions[i] = state.head<3>();
    current_t = samples_[i].source_time_s;
  }
  if (latest_state != nullptr) {
    *latest_state = state;
  }
  if (latest_spin != nullptr) *latest_spin = omega;
  return true;
}

BallState BatchPhysicsEstimator::estimate() noexcept {
  bounce_velocity_offset_.setZero();
  bool prior_fit = false;
  if (config_.single_flight_only && !flight_bounce_seen_) {
    // Until the contact detector has enough confirmation frames, a visible
    // near-table reversal is not a free-flight fit. Keep the previous clean
    // candidate rather than fitting a velocity through the impulse.
    for (std::size_t i = 1; i + 1 < sample_count_; ++i) {
      if (contact_minimum(i) &&
          samples_[i - 1].position.z() - samples_[i].position.z() >=
              config_.bounce_min_reversal_m &&
          samples_[i + 1].position.z() - samples_[i].position.z() >=
              config_.bounce_min_reversal_m) {
        BallState pending;
        pending.reason = "contact_confirmation_pending";
        return pending;
      }
    }
  }
  if ((config_.single_flight_only || config_.post_bounce_min_span_s > 0.0) &&
      flight_bounce_seen_ &&
      sample_count_ > 0) {
    const double min_span = config_.post_bounce_min_span_s > 0.0
        ? config_.post_bounce_min_span_s : config_.min_span_s;
    const double cutoff = last_bounce_source_time_s_ +
        config_.post_bounce_exclusion_s;
    std::size_t first = 0;
    while (first < sample_count_ && samples_[first].source_time_s <= cutoff)
      ++first;
    if (sample_count_ - first >= config_.min_samples &&
        samples_[sample_count_ - 1].source_time_s - samples_[first].source_time_s +
                1.0e-12 >= min_span) {
      EstimatorConfig post_config = config_;
      post_config.min_span_s = min_span;
      post_config.post_bounce_min_span_s = 0.0;  // no recursive contact fit
      BatchPhysicsEstimator post(physics_, post_config, spin_config_);
      for (std::size_t i = first; i < sample_count_; ++i) post.push(samples_[i]);
      if (spin_after_contact_valid_) post.set_free_flight_spin(spin_after_contact_);
      BallState measured = post.estimate();
      if (measured.valid && !measured.bounce_epoch_active) {
        measured.bounce_epoch_active = true;
        measured.bounce_source_time_s = last_bounce_source_time_s_;
        measured.pre_bounce_samples = 0;
        measured.post_bounce_samples = measured.sample_count;
        measured.reason = "post_bounce_free_flight";
        return measured;
      }
    }
    if (config_.single_flight_only) {
      // The new flight is too short for its own fit. With the prior: the
      // window through the contact, the table impulse a prior (below).
      prior_fit = config_.post_bounce_prior_enabled && bounce_transition_active() &&
          bounce_index_ + 1 >= config_.post_bounce_prior_min_pre_samples &&
          sample_count_ - (bounce_index_ + 1) >= config_.post_bounce_prior_min_post_samples &&
          samples_[sample_count_ - 1].source_time_s - last_bounce_source_time_s_ + 1.0e-12 >=
              config_.post_bounce_prior_min_post_span_s;
      if (!prior_fit) {
        BallState pending;
        pending.bounce_epoch_active = true;
        pending.bounce_source_time_s = last_bounce_source_time_s_;
        pending.reason = "post_bounce_segment_not_ready";
        return pending;
      }
    }
  }
  BallState output;
  output.spin_model_enabled = config_.spin_enabled;
  output.sample_count = sample_count_;
  output.sample_span_s = sample_span_s();
  output.bounce_transition_used = bounce_transition_active();
  output.bounce_epoch_active = flight_bounce_seen_;
  if (output.bounce_transition_used) {
    output.bounce_source_time_s = samples_[bounce_index_].source_time_s;
    output.pre_bounce_samples = bounce_index_ + 1;
    output.post_bounce_samples = sample_count_ - output.pre_bounce_samples;
  } else if (flight_bounce_seen_) {
    output.bounce_source_time_s = last_bounce_source_time_s_;
    output.post_bounce_samples = post_bounce_only_ ? sample_count_ : 0;
  }
  if (sample_count_ < config_.min_samples ||
      output.sample_span_s + 1.0e-12 < config_.min_span_s) {
    output.reason = "estimator_not_ready";
    return output;
  }

  prepare_spin();
  State6 state;
  if (!initial_state(state)) {
    output.reason = "initial_fit_failed";
    return output;
  }

  constexpr std::array<double, 6> perturbation{
      1.0e-4, 1.0e-4, 1.0e-4, 1.0e-3, 1.0e-3, 1.0e-3};

  using State9 = Eigen::Matrix<double, 9, 1>;
  using Matrix9 = Eigen::Matrix<double, 9, 9>;
  constexpr double offset_perturbation = 1.0e-3;
  Vec3 offset = Vec3::Zero();  // post_bounce_prior: correction of the velocity after the contact
  for (int iteration = 0; iteration < config_.robust_iterations; ++iteration) {
    bounce_velocity_offset_ = offset;
    if (!simulate_positions(state, predicted_[0])) {
      output.reason = "physics_fit_diverged";
      return output;
    }
    const Vec3 velocity_in = contact_velocity_in_;
    for (int column = 0; column < 6; ++column) {
      State6 shifted = state;
      shifted[column] += perturbation[static_cast<std::size_t>(column)];
      if (!simulate_positions(shifted, predicted_[static_cast<std::size_t>(column + 1)])) {
        output.reason = "physics_jacobian_diverged";
        return output;
      }
    }
    if (prior_fit) {
      for (int axis = 0; axis < 3; ++axis) {
        bounce_velocity_offset_ = offset;
        bounce_velocity_offset_[axis] += offset_perturbation;
        if (!simulate_positions(state, predicted_[static_cast<std::size_t>(7 + axis)])) {
          output.reason = "physics_jacobian_diverged";
          return output;
        }
      }
      bounce_velocity_offset_ = offset;
    }

    Matrix6 normal = Matrix6::Zero();
    State6 gradient = State6::Zero();
    // post_bounce_prior: the blocks of the three further unknowns
    Eigen::Matrix<double, 6, 3> normal_cross = Eigen::Matrix<double, 6, 3>::Zero();
    Eigen::Matrix3d normal_offset = Eigen::Matrix3d::Zero();
    Vec3 gradient_offset = Vec3::Zero();
    for (std::size_t i = 0; i < sample_count_; ++i) {
      const Vec3 residual = predicted_[0][i] - samples_[i].position;
      const double residual_norm = residual.norm();
      const double weight = residual_norm <= config_.huber_delta_m
          ? 1.0
          : config_.huber_delta_m / std::max(residual_norm, 1.0e-12);
      const double age_s =
          samples_[sample_count_ - 1].source_time_s - samples_[i].source_time_s;
      const double recency_weight = config_.recency_half_life_s > 0.0
          ? std::exp2(-std::max(0.0, age_s) / config_.recency_half_life_s)
          : 1.0;
      const double combined_weight = weight * recency_weight;
      Eigen::Matrix<double, 3, 6> jacobian;
      for (int column = 0; column < 6; ++column) {
        jacobian.col(column) =
            (predicted_[static_cast<std::size_t>(column + 1)][i] - predicted_[0][i]) /
            perturbation[static_cast<std::size_t>(column)];
      }
      normal.noalias() += combined_weight * jacobian.transpose() * jacobian;
      gradient.noalias() += combined_weight * jacobian.transpose() * residual;
      if (prior_fit) {
        Eigen::Matrix3d jacobian_offset;
        for (int axis = 0; axis < 3; ++axis) {
          jacobian_offset.col(axis) =
              (predicted_[static_cast<std::size_t>(7 + axis)][i] - predicted_[0][i]) /
              offset_perturbation;
        }
        normal_cross.noalias() += combined_weight * jacobian.transpose() * jacobian_offset;
        normal_offset.noalias() += combined_weight * jacobian_offset.transpose() * jacobian_offset;
        gradient_offset.noalias() += combined_weight * jacobian_offset.transpose() * residual;
      }
    }
    State6 step;
    if (prior_fit) {
      // The prior: the correction is zero, with the spread of real bounces
      // about the table model. In units of the samples' own scatter.
      const double sample_variance =
          config_.post_bounce_prior_sample_sigma_m * config_.post_bounce_prior_sample_sigma_m;
      const double sigma_h = std::max(
          0.05, config_.post_bounce_prior_sigma_h * velocity_in.head<2>().norm());
      const double sigma_v = std::max(
          0.05, config_.post_bounce_prior_sigma_v * std::abs(velocity_in.z()));
      const Vec3 prior_weight(sample_variance / (sigma_h * sigma_h),
                              sample_variance / (sigma_h * sigma_h),
                              sample_variance / (sigma_v * sigma_v));
      Matrix9 normal9 = Matrix9::Zero();
      State9 gradient9;
      normal9.topLeftCorner<6, 6>() = normal;
      normal9.topRightCorner<6, 3>() = normal_cross;
      normal9.bottomLeftCorner<3, 6>() = normal_cross.transpose();
      normal9.bottomRightCorner<3, 3>() = normal_offset;
      gradient9.head<6>() = gradient;
      gradient9.tail<3>() = gradient_offset;
      for (int axis = 0; axis < 3; ++axis) {
        normal9(6 + axis, 6 + axis) += prior_weight[axis];
        gradient9[6 + axis] += prior_weight[axis] * offset[axis];
      }
      normal9.diagonal().array() += 1.0e-8;
      const auto ldlt9 = normal9.ldlt();
      if (ldlt9.info() != Eigen::Success) {
        output.reason = "physics_normal_singular";
        return output;
      }
      const State9 step9 = ldlt9.solve(gradient9);
      if (!step9.allFinite()) {
        output.reason = "physics_step_nonfinite";
        return output;
      }
      step = step9.head<6>();
      offset -= step9.tail<3>();
      bounce_velocity_offset_ = offset;
    } else {
    normal.diagonal().array() += 1.0e-8;
    const auto ldlt = normal.ldlt();
    if (ldlt.info() != Eigen::Success) {
      output.reason = "physics_normal_singular";
      return output;
    }
    step = ldlt.solve(gradient);
    if (!step.allFinite()) {
      output.reason = "physics_step_nonfinite";
      return output;
    }
    }
    state -= step;
    if (!state.allFinite()) {
      output.reason = "physics_state_nonfinite";
      return output;
    }
    if (step.norm() < 1.0e-7) {
      break;
    }
  }

  if (!simulate_positions(state, predicted_[0])) {
    output.reason = "physics_final_diverged";
    return output;
  }
  double squared_sum = 0.0;
  double residual_max = 0.0;
  for (std::size_t i = 0; i < sample_count_; ++i) {
    const double residual = (predicted_[0][i] - samples_[i].position).norm();
    squared_sum += residual * residual;
    residual_max = std::max(residual_max, residual);
  }

  State6 latest;
  Vec3 latest_spin;
  if (!simulate_positions(state, predicted_[0], &latest, &latest_spin)) {
    output.reason = "physics_latest_diverged";
    return output;
  }
  output.position = latest.head<3>();
  output.velocity = latest.tail<3>();
  output.physics_spin = bounce_transition_active() && post_spin_.valid ? post_spin_ : pre_spin_;
  output.physics_spin.omega_rad_s = latest_spin;
  if (bounce_transition_active() && !post_spin_.valid && pre_spin_.valid)
    output.physics_spin.reason = "spin_propagated_through_observed_contact";
  if (config_.spin_enabled && !pre_spin_.valid && free_flight_spin_valid_ &&
      !bounce_transition_active())
    output.physics_spin.reason = "spin_from_velocity_change_at_contact";
  output.source_time_s = samples_[sample_count_ - 1].source_time_s;
  output.residual_rms_m = std::sqrt(squared_sum / static_cast<double>(sample_count_));
  output.residual_max_m = residual_max;
  output.valid = output.position.allFinite() && output.velocity.allFinite() &&
                 std::isfinite(output.source_time_s);
  output.reason = output.valid ? (prior_fit ? "post_bounce_prior_fit" : "estimate_valid")
                               : "estimate_nonfinite";
  return output;
}

}  // namespace hope_planner_cpp
