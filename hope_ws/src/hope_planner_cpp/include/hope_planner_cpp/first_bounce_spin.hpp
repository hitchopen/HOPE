#pragma once

#include "hope_planner_cpp/ball_dynamics.hpp"
#include "hope_planner_cpp/batch_physics_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace hope_planner_cpp {

// A served ball bounces on the sender's half before it crosses the net. That
// bounce gives it top spin, and with it the ball keeps 0.8-1.1 of its
// horizontal speed at the bounce on our half; a ball without spin keeps 0.58.
// The mocap orientation rarely yields a spin on such balls (coherence 0.2), so
// the future bounce was predicted for a ball without spin: the arrival came
// out 0.18 s late and the commit fell after the real bounce.
//
// The table impulse changes the ball's angular velocity by
//   d(omega) = (dv.y, -dv.x, 0) / ((2/3) r)
// whatever its spin was before (table_contact in ball_dynamics.hpp), and dv is
// measured: the horizontal velocity fitted after the bounce minus the one
// fitted before it. The spin before the bounce is not observable and is taken
// as zero. Measured once, from the first fit after the bounce: on the recorded
// serves of 2026-11-23 a longer fit (more drag and Magnus to undo) and a spin
// before the bounce inferred from the grip law were both worse.
struct CarriedSpinConfig {
  // Off = the flight is predicted exactly as before.
  bool enabled = false;
  double net_x = 1.37;
  // The bounce is the sender's when it lies at least this far beyond the net.
  double margin_m = 0.05;
  double evaluation_period_s = 0.01;
  // 400 rad/s is a ball rolling at 8 m/s; anything above is a bad fit.
  double max_rad_s = 400.0;
  // A velocity fitted more than this long before the bounce is not its
  // incoming velocity.
  double max_pre_age_s = 0.08;
  // The ball must already be coming at the bounce: a feeder who bounces the
  // ball on the table and then hits it shows a contact too, and the velocity
  // change across it is the racket's.
  double min_incoming_speed_mps = 1.0;
  // A table impulse on a ball without spin slows it along its path by at most
  // min(gain * speed, mu * (1 + e) * |vz|). Anything well outside that was not
  // such a contact, and nothing is carried.
  double impulse_tolerance = 1.5;
  double impulse_noise_mps = 0.2;
};

class FirstBounceSpin {
 public:
  FirstBounceSpin(BallPhysics physics, EstimatorConfig estimator,
                  SpinEstimatorConfig spin, CarriedSpinConfig config)
      : physics_(physics), config_(config),
        estimator_(physics, single_flight(estimator), spin) {}

  void reset() noexcept {
    estimator_.reset();
    have_pre_ = valid_ = finished_ = false;
    omega_.setZero();
    last_evaluation_s_ = -std::numeric_limits<double>::infinity();
    bounce_source_time_s_ = std::numeric_limits<double>::quiet_NaN();
    sender_bounce_source_time_s_ = std::numeric_limits<double>::quiet_NaN();
  }

  // Every exposure of the incoming flight, from its first sample on.
  void push(const BallSample& sample) noexcept {
    if (!config_.enabled || finished_) return;
    estimator_.push(sample);
    if (sample.source_time_s - last_evaluation_s_ + 1e-9 < config_.evaluation_period_s) return;
    last_evaluation_s_ = sample.source_time_s;
    const BallState state = estimator_.estimate();
    if (!state.valid) return;
    if (!state.bounce_epoch_active) {
      if (state.position.x() <= config_.net_x) { finished_ = true; return; }  // came over without a bounce
      pre_ = state;
      have_pre_ = true;
      return;
    }
    // The first fit after a contact. If the ball is already on our side the
    // contact may have been ours: no measurement.
    if (state.position.x() <= config_.net_x) { finished_ = true; return; }
    finished_ = true;  // one measurement per flight
    const double bounce_s = state.bounce_source_time_s;
    if (!have_pre_ || !std::isfinite(bounce_s) || bounce_s - pre_.source_time_s > config_.max_pre_age_s ||
        bounce_s < pre_.source_time_s) return;
    const double before_s = bounce_s - pre_.source_time_s;
    const double bounce_x = pre_.position.x() + pre_.velocity.x() * before_s;
    if (bounce_x <= config_.net_x + config_.margin_m) return;
    sender_bounce_source_time_s_ = bounce_s;
    const Vec3 zero = Vec3::Zero();
    // Both fits carried to the instant of the contact (gravity and drag).
    const Vec3 pre_mid = pre_.velocity + 0.5 * before_s * ball_acceleration(physics_, pre_.velocity, zero);
    const Vec3 v_in = pre_.velocity + before_s * ball_acceleration(physics_, pre_mid, zero);
    const double after_s = state.source_time_s - bounce_s;
    const Vec3 post_mid = state.velocity - 0.5 * after_s * ball_acceleration(physics_, state.velocity, zero);
    const Vec3 v_out = state.velocity - after_s * ball_acceleration(physics_, post_mid, zero);
    const Vec3 dv(v_out.x() - v_in.x(), v_out.y() - v_in.y(), 0.0);
    const double speed_in = std::hypot(v_in.x(), v_in.y());
    if (!(v_in.x() <= -config_.min_incoming_speed_mps) || !(v_in.z() < 0.0) || !(v_out.z() > 0.0)) return;
    const Vec3 along_path(v_in.x() / speed_in, v_in.y() / speed_in, 0.0);
    const double along = dv.dot(along_path);  // negative: slowed
    const double across = (dv - along * along_path).norm();
    const double limit = config_.impulse_tolerance * std::min(
        std::max(0.0, physics_.table_tangential_gain) * speed_in,
        std::max(0.0, physics_.table_friction_cap_mu) * (1.0 + physics_.restitution_v) * std::abs(v_in.z())) +
        config_.impulse_noise_mps;
    if (along > config_.impulse_noise_mps || -along > limit || across > limit) return;
    Vec3 omega = Vec3(dv.y(), -dv.x(), 0.0) / ((2.0 / 3.0) * physics_.radius);
    if (!omega.allFinite()) return;
    const double norm = omega.norm();
    if (norm > config_.max_rad_s) omega *= config_.max_rad_s / norm;
    omega_ = omega;
    bounce_source_time_s_ = bounce_s;
    valid_ = true;
  }

  bool valid() const noexcept { return valid_; }
  const Vec3& omega_rad_s() const noexcept { return omega_; }
  double bounce_source_time_s() const noexcept { return bounce_source_time_s_; }
  // Time of a table contact beyond the net, whether or not a spin could be
  // measured from it (NaN: none seen). The flight towards us starts there.
  double sender_bounce_source_time_s() const noexcept { return sender_bounce_source_time_s_; }

 private:
  static EstimatorConfig single_flight(EstimatorConfig config) {
    config.single_flight_only = true;
    // A serve is in the air for 0.09-0.18 s between the racket and the table:
    // the velocity before the bounce has to come from a short fit.
    config.min_span_s = std::min(config.min_span_s, 0.04);
    config.min_samples = std::min<std::size_t>(config.min_samples, 12);
    return config;
  }

  BallPhysics physics_;
  CarriedSpinConfig config_;
  BatchPhysicsEstimator estimator_;
  BallState pre_;
  Vec3 omega_ = Vec3::Zero();
  double last_evaluation_s_ = -std::numeric_limits<double>::infinity();
  double bounce_source_time_s_ = std::numeric_limits<double>::quiet_NaN();
  double sender_bounce_source_time_s_ = std::numeric_limits<double>::quiet_NaN();
  bool have_pre_ = false;
  bool valid_ = false;
  bool finished_ = false;
};

}  // namespace hope_planner_cpp
