#pragma once

#include "hope_planner_cpp/trajectory_predictor.hpp"
#include <cmath>
#include <limits>
#include <stdexcept>

namespace hope_planner_cpp {

struct FutureContactConfig {
  bool spin_enabled = false;
  bool magnus_enabled = false;
  double tangential_gain = BallPhysics{}.table_tangential_gain;
  double omega_scale = 1.0;
  double min_coherence = 0.4;
  // In spin-aware control, an unknown incoming spin is not evidence of zero
  // slip at a future table contact. Wait for an observed post-contact arc.
  // The physical model remains available explicitly for legacy/offline replay.
  bool require_spin_for_future_contact = true;
};

// The spin a served ball got at its bounce on the sender's half
// (first_bounce_spin.hpp), with the time of that bounce when the holder's
// clock is the estimator's (NaN in a receiver that only sees the samples
// after it).
struct CarriedSpin {
  Vec3 omega_rad_s = Vec3::Zero();
  double bounce_source_time_s = std::numeric_limits<double>::quiet_NaN();
  bool valid = false;
  // Fitted to the bend of the flight (flight_spin.hpp), not measured at a
  // bounce: it bends the flight up to the table and the contact stays the
  // calibrated one. On the wire: first_bounce_exposure_unix_ns == -1.
  bool flight_only = false;
  // The spin the ball left OUR half with (own_bounce_spin.hpp): what it had
  // before plus what the velocity change at that contact gave it. It belongs to
  // the flight after that contact and to nothing before it: the state fit of
  // that flight takes it (BatchPhysicsEstimator::set_spin_after_contact /
  // set_free_flight_spin) and hands it on as the state's physics spin. On the
  // wire: first_bounce_exposure_unix_ns == -2.
  bool own_bounce = false;
};

// Shared by the causal packet preview and the receiving Planner. Unusable
// orientation still permits free flight, but cannot finalize an unobserved
// table contact in spin-aware control. A later measured arc can resolve it.
// Magnus is opt-in and shares the estimator's segment-consistent spin.
// No change to an already published strike deadline.
class FutureContactPredictor {
 public:
  static constexpr const char* kUnobservedSpinContact =
      "future_contact_spin_unobserved";
  FutureContactPredictor(BallPhysics fallback, PlannerConfig planner,
                         TableParams table, FutureContactConfig config = {})
      : config_(validate(config)), fallback_(fallback, planner, table),
        spin_(spin_physics(fallback, config_), planner, table) {}

  bool uses_spin(const SpinEstimate& spin) const noexcept {
    return config_.spin_enabled && spin.valid && spin.omega_rad_s.allFinite() &&
        std::isfinite(spin.coherence) && spin.coherence >= config_.min_coherence;
  }

  // `carried` stands in for an unusable measured spin while the bounce on our
  // half is still ahead. A contact the state fit observed after the carried
  // one (the bounce on our side) supersedes it.
  StrikeTarget predict(const BallState& state, double x_hit,
                       const SpinEstimate& spin,
                       const CarriedSpin& carried = {}) const noexcept {
    const SpinEstimate& effective = state.spin_model_enabled ? state.physics_spin : spin;
    if (uses_spin(effective)) {
      return spin_.predict_with_spin(state, x_hit,
          config_.omega_scale * effective.omega_rad_s,
          config_.magnus_enabled ? SpinPhysicsMode::kVenueGripBounceAndMagnus
                                 : SpinPhysicsMode::kVenueGripBounce);
    }
    // A measured contact can create spin even when the incoming orientation
    // was unavailable. Preserve that zero-prior impulse from the state fit.
    const Vec3 prior = state.spin_model_enabled ? effective.omega_rad_s : Vec3::Zero();
    const bool later_contact = (state.bounce_epoch_active || state.bounce_transition_used) &&
        !(std::isfinite(carried.bounce_source_time_s) &&
          state.bounce_source_time_s <= carried.bounce_source_time_s + 0.05);
    // A spin measured at a bounce on the sender's half (first_bounce_spin.hpp)
    // goes into flight and contact. One fitted to the bend of the flight
    // (flight_spin.hpp) bends the flight up to the bounce, and the bounce stays
    // the calibrated one. Predicted from a state after that bounce which carries
    // no bounce flag (the packetizer's single-flight fit: every solve of the
    // Gate3 runs of 2026-11-24), the same spin bends what is left of the flight
    // and is the ball's spin at the strike, which the racket target reads. That
    // is how the flag acts on balls launched with top spin in Gate3 (returns of
    // 80 / 120 rad/s balls 50 / 20% -> 100% legal; the crossing itself is
    // predicted no better). The true spin after the bounce is larger (120 ->
    // 180-200 rad/s in the simulator).
    // Measured at the bounce on OUR half: the state is of the flight after it
    // and its fit already holds this spin (prior). A fit that was not given it
    // still gets it for the rest of the flight.
    const bool own_bounce = carried.valid && carried.own_bounce;
    const Vec3 after_bounce = own_bounce && prior.isZero(0.0) && carried.omega_rad_s.allFinite()
        ? carried.omega_rad_s : prior;
    const bool measured_at_bounce = !carried.flight_only && !own_bounce;
    if (carried.valid && carried.omega_rad_s.allFinite() && !later_contact && measured_at_bounce) {
      return spin_.predict_with_spin(state, x_hit, carried.omega_rad_s,
          config_.magnus_enabled ? SpinPhysicsMode::kVenueGripBounceAndMagnus
                                 : SpinPhysicsMode::kVenueGripBounce);
    }
    const bool flight_spin = carried.valid && carried.omega_rad_s.allFinite() && !later_contact &&
        carried.flight_only && config_.magnus_enabled && prior.isZero(0.0);
    StrikeTarget result = fallback_.predict_with_spin(state, x_hit,
        flight_spin ? carried.omega_rad_s : after_bounce,
        flight_spin ? SpinPhysicsMode::kVenueGripBounceFlightSpin
                    : config_.magnus_enabled ? SpinPhysicsMode::kVenueGripBounceAndMagnus
                                             : SpinPhysicsMode::kVenueGripBounce);
    if (config_.require_spin_for_future_contact &&
        (config_.spin_enabled || config_.magnus_enabled) &&
        result.valid && result.predicted_bounces > 0) {
      result.valid = false;
      result.reason = kUnobservedSpinContact;
    }
    return result;
  }

 private:
  static FutureContactConfig validate(FutureContactConfig c) {
    const auto unit = [](double v) { return std::isfinite(v) && v >= 0.0 && v <= 1.0; };
    if (!unit(c.tangential_gain) || !unit(c.omega_scale) || !unit(c.min_coherence))
      throw std::invalid_argument("invalid future contact spin configuration");
    return c;
  }
  static BallPhysics spin_physics(BallPhysics p, const FutureContactConfig& c) {
    p.table_tangential_gain = c.tangential_gain;
    return p;
  }
  FutureContactConfig config_;
  TrajectoryPredictor fallback_;
  TrajectoryPredictor spin_;
};

}  // namespace hope_planner_cpp
