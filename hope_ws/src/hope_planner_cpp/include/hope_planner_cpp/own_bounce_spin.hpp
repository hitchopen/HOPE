#pragma once

#include "hope_planner_cpp/ball_dynamics.hpp"
#include "hope_planner_cpp/batch_physics_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace hope_planner_cpp {

// The bounce on OUR half gives the ball top spin: a ball that came without any
// leaves the table with 60-100 rad/s. The orientation of the tracked ball rarely
// yields a spin there, so the flight after the bounce was fitted and predicted
// as that of a ball which does not turn. A rising top-spin ball is pushed on by
// the Magnus force (it about cancels the drag) and then dips; fitted without
// spin, the first 80 ms after the bounce end with a velocity that is too slow.
// In the simulator (Gate3, no ball orientation) the command made 0.17 s after
// the bounce missed the crossing by 15 ms and 4.9 cm; with the spin 1 ms, 0.2 cm.
//
// The table impulse changes the angular velocity by
//   d(omega) = (dv.y, -dv.x, 0) / ((2/3) r)
// (table_contact in ball_dynamics.hpp), and dv is measured: the horizontal
// velocity fitted after the bounce minus the one fitted before it. Whatever
// spin the ball had before the bounce (the first-bounce spin of a serve or the
// spin fitted to the flight, when there is one) is added by the owner.
//
// What the recorded balls say (tools/real/bounce_spin.py, 2026-11-24): on human
// rally balls the miss 0.20 s ahead goes from 3.1 to 2.2 cm; on the robot
// sessions of 2026-11-23 it does not improve (1.7 -> 2.4, 1.9 -> 2.1 cm): there
// the ball arrives 9-17 ms later than any of these predictions says, and slow
// balls dip about half as much as the spin predicts. Hence `scale`, and off by
// default.
struct OwnBounceSpinConfig {
  // Off = the flight after the bounce is fitted and predicted exactly as before.
  bool enabled = false;
  double net_x = 1.37;
  // The bounce is ours when it lies on our side of the net by this margin.
  double margin_m = 0.05;
  // Share of the measured spin that is used.
  double scale = 1.0;
  // Until the contact is seen. After it every exposure is evaluated: the
  // measurement has to be there when the commit's own fit of the flight after
  // the bounce becomes ready.
  double evaluation_period_s = 0.01;
  // 400 rad/s is a ball rolling at 8 m/s; anything above is a bad fit.
  double max_rad_s = 400.0;
  // A velocity fitted more than this long before the bounce is not its
  // incoming velocity.
  double max_pre_age_s = 0.08;
  double min_incoming_speed_mps = 1.0;
  // A table impulse slows the ball along its path by at most
  // min(gain * slip, mu * (1 + e) * |vz|), and the slip of a ball with back
  // spin is larger than its speed. Anything well outside that was not such a
  // contact (the net, the edge), and nothing is measured.
  double impulse_tolerance = 1.5;
  double impulse_noise_mps = 0.2;
};

class OwnBounceSpin {
 public:
  OwnBounceSpin(BallPhysics physics, EstimatorConfig estimator,
                SpinEstimatorConfig spin, OwnBounceSpinConfig config)
      : physics_(physics), config_(config),
        estimator_(physics, single_flight(estimator), spin) {}

  void reset() noexcept {
    estimator_.reset();
    have_pre_ = valid_ = finished_ = false;
    change_.setZero();
    last_evaluation_s_ = -std::numeric_limits<double>::infinity();
    bounce_source_time_s_ = std::numeric_limits<double>::quiet_NaN();
    skip_until_s_ = -std::numeric_limits<double>::infinity();
  }

  // Every exposure of the incoming flight, from its first sample on.
  void push(const BallSample& sample) noexcept {
    if (!config_.enabled || finished_ || sample.source_time_s <= skip_until_s_) return;
    estimator_.push(sample);
    if (!estimator_.bounce_epoch_active() &&
        sample.source_time_s - last_evaluation_s_ + 1e-9 < config_.evaluation_period_s) return;
    last_evaluation_s_ = sample.source_time_s;
    const BallState state = estimator_.estimate();
    if (!state.bounce_epoch_active) {
      if (state.valid) {
        pre_ = state;
        have_pre_ = true;
      }
      return;
    }
    const double bounce_s = state.bounce_source_time_s;
    const bool usable_pre = have_pre_ && std::isfinite(bounce_s) && bounce_s >= pre_.source_time_s &&
        bounce_s - pre_.source_time_s <= config_.max_pre_age_s;
    const double before_s = usable_pre ? bounce_s - pre_.source_time_s : 0.0;
    if (usable_pre &&
        pre_.position.x() + pre_.velocity.x() * before_s > config_.net_x + config_.margin_m) {
      // The sender's bounce (a serve). The estimator follows one contact per
      // flight: start again behind it, so that ours is recognised when it comes.
      estimator_.reset();
      have_pre_ = false;
      skip_until_s_ = bounce_s + exclusion_s_;
      return;
    }
    if (!state.valid) return;  // the flight after the contact is not fitted yet
    const double after_bounce_s = state.source_time_s - bounce_s;
    if (!usable_pre && std::isfinite(bounce_s) &&
        state.position.x() - state.velocity.x() * after_bounce_s > config_.net_x + config_.margin_m) {
      // The sender's bounce again, of a ball first seen too late for a fit before it.
      estimator_.reset();
      skip_until_s_ = sample.source_time_s;
      return;
    }
    finished_ = true;          // one measurement per flight, from the first fit after the bounce
    if (!usable_pre || pre_.position.x() + pre_.velocity.x() * before_s > config_.net_x - config_.margin_m) return;
    const Vec3 zero = Vec3::Zero();
    // Both fits carried to the instant of the contact (gravity and drag).
    const Vec3 pre_mid = pre_.velocity + 0.5 * before_s * ball_acceleration(physics_, pre_.velocity, zero);
    const Vec3 v_in = pre_.velocity + before_s * ball_acceleration(physics_, pre_mid, zero);
    const double after_s = after_bounce_s;
    const Vec3 post_mid = state.velocity - 0.5 * after_s * ball_acceleration(physics_, state.velocity, zero);
    const Vec3 v_out = state.velocity - after_s * ball_acceleration(physics_, post_mid, zero);
    const Vec3 dv(v_out.x() - v_in.x(), v_out.y() - v_in.y(), 0.0);
    const double speed_in = std::hypot(v_in.x(), v_in.y());
    if (!(v_in.x() <= -config_.min_incoming_speed_mps) || !(v_in.z() < 0.0) || !(v_out.z() > 0.0)) return;
    const Vec3 along_path(v_in.x() / speed_in, v_in.y() / speed_in, 0.0);
    const double along = dv.dot(along_path);  // negative: slowed
    const double across = (dv - along * along_path).norm();
    const double limit = config_.impulse_tolerance *
        std::max(0.0, physics_.table_friction_cap_mu) * (1.0 + physics_.restitution_v) * std::abs(v_in.z()) +
        config_.impulse_noise_mps;
    if (std::abs(along) > limit || across > limit) return;
    Vec3 omega = Vec3(dv.y(), -dv.x(), 0.0) / ((2.0 / 3.0) * physics_.radius);
    if (!omega.allFinite()) return;
    const double norm = omega.norm();
    if (norm > config_.max_rad_s) omega *= config_.max_rad_s / norm;
    change_ = omega;
    bounce_source_time_s_ = bounce_s;
    valid_ = true;
  }

  bool valid() const noexcept { return valid_; }
  // The spin after the bounce of a ball that came with `before`.
  Vec3 omega_rad_s(const Vec3& before = Vec3::Zero()) const noexcept {
    Vec3 omega = config_.scale * (before + change_);
    const double norm = omega.norm();
    if (norm > config_.max_rad_s) omega *= config_.max_rad_s / norm;
    return omega;
  }
  // What the contact added (rad/s, unscaled).
  const Vec3& change_rad_s() const noexcept { return change_; }
  double bounce_source_time_s() const noexcept { return bounce_source_time_s_; }

 private:
  EstimatorConfig single_flight(EstimatorConfig config) {
    config.single_flight_only = true;
    // The velocity before the bounce has to come from whatever was seen of the
    // flight into the table; the fit after it is the commit's own first one.
    config.min_span_s = std::min(config.min_span_s, 0.04);
    config.min_samples = std::min<std::size_t>(config.min_samples, 12);
    exclusion_s_ = config.post_bounce_exclusion_s;
    return config;
  }

  BallPhysics physics_;
  OwnBounceSpinConfig config_;
  double exclusion_s_ = 0.008;
  BatchPhysicsEstimator estimator_;
  BallState pre_;
  Vec3 change_ = Vec3::Zero();
  double bounce_source_time_s_ = std::numeric_limits<double>::quiet_NaN();
  double skip_until_s_ = -std::numeric_limits<double>::infinity();
  double last_evaluation_s_ = -std::numeric_limits<double>::infinity();
  bool have_pre_ = false;
  bool valid_ = false;
  bool finished_ = false;
};

}  // namespace hope_planner_cpp
