#pragma once
#include "continuous_spin.hpp"
#include "fitted_target.hpp"

namespace hope_planner_cpp::return_spin {
struct Input {
  bool in_domain = false;
  bool has_observation = false;
  Vec3 measured = Vec3::Zero();
  Vec3 propagated = Vec3::Zero();
  Vec3 calibrated = Vec3::Zero();
  double lead = 0.;
};

// An immutable packet is its own observation history. Retries, skipped revisions and
// changes of flight cannot give a packet observations newer than its last exposure.
inline rotation_track::ContinuousSpin observe(const BallSample* samples, std::size_t count) {
  rotation_track::ContinuousSpinTracker tracker;
  rotation_track::ContinuousSpin result;
  for (std::size_t i = 0; i < count; ++i) result = tracker.update(samples[i]);
  return result;
}

inline Input inputs(const StrikeTarget& native, const BallState& state,
                    const FutureContactPredictor& predictor, const CarriedSpin& carry,
                    const rotation_track::ContinuousSpin& observation, double exposure) {
  Input out;
  out.lead = native.strike_source_time_s - exposure;
  if (!native.valid || !state.valid || !state.spin_model_enabled ||
      !native.ball_position.allFinite() || !native.ball_velocity.allFinite() ||
      !native.ball_spin_rad_s.allFinite() || !std::isfinite(out.lead) ||
      out.lead <= 0. || out.lead > .85 || native.ball_velocity.x() >= -.45 ||
      native.predicted_bounces < 0 || native.predicted_bounces > 1) return out;
  StrikeTarget propagated = native;
  if (observation.use_estimate && observation.omega.allFinite()) {
    BallState measured_state = state;
    measured_state.physics_spin.valid = true;
    measured_state.physics_spin.coherence = 1.;
    measured_state.physics_spin.omega_rad_s = observation.omega;
    auto trial = predictor.predict(measured_state, native.ball_position.x(), measured_state.physics_spin, carry);
    if (trial.valid && trial.ball_spin_rad_s.allFinite()) {
      propagated = trial;
      out.has_observation = true;
      out.measured = observation.omega;
    }
  }
  out.propagated = propagated.ball_spin_rad_s;
  out.calibrated = rotation_track::adapt_return_spin(native, propagated, exposure, out.has_observation).ball_spin_rad_s;
  out.in_domain = out.calibrated.allFinite();
  return out;
}
}  // namespace hope_planner_cpp::return_spin
