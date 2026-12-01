#pragma once

#include "hope_planner_cpp/types.hpp"

#include <Eigen/Core>

#include <array>
#include <cstddef>
#include <limits>

namespace hope_planner_cpp {

// Non-recursive robust physical fit.  Every estimate is rebuilt from the
// current raw-position window; no previous state, covariance, Kalman gain, or
// source-gap restart participates in the result.
class BatchPhysicsEstimator {
 public:
  BatchPhysicsEstimator(BallPhysics physics, EstimatorConfig config,
                        SpinEstimatorConfig spin_config = {});

  void reset() noexcept;
  // Start a new incoming net-to-racket flight without discarding the raw
  // history already collected before the net. This clears only contact-epoch
  // bookkeeping so one physical table bounce remains persistent per flight.
  void begin_flight() noexcept;
  void push(const BallSample& sample) noexcept;
  BallState estimate() noexcept;

  // The spin the ball left the table with at the contact of this flight, measured
  // elsewhere from the velocity change at that contact (own_bounce_spin.hpp). In
  // single-flight mode the free flight after the observed contact is fitted with
  // it when the orientation gives no spin; without it that flight is fitted as
  // one of a ball that does not turn, and the fit ends with a velocity that is
  // too slow (a rising top-spin ball is pushed on by the Magnus force). Cleared
  // by reset() and begin_flight().
  void set_spin_after_contact(const Vec3& omega_rad_s) noexcept;
  // The same for a window that holds one free flight and no contact (a receiver
  // that is sent the samples after the contact only). Cleared by reset().
  void set_free_flight_spin(const Vec3& omega_rad_s) noexcept;

  std::size_t sample_count() const noexcept { return sample_count_; }
  double sample_span_s() const noexcept;
  bool bounce_detected() const noexcept { return bounce_detected_; }
  bool bounce_transition_active() const noexcept;
  bool bounce_epoch_active() const noexcept { return flight_bounce_seen_; }
  const BallSample* latest_sample() const noexcept;

 private:
  using State6 = Eigen::Matrix<double, 6, 1>;
  using Matrix6 = Eigen::Matrix<double, 6, 6>;

  bool initial_state(State6& state) const noexcept;
  bool simulate_positions(
      const State6& initial,
      std::array<Vec3, kMaxEstimatorSamples>& positions,
      State6* latest_state = nullptr, Vec3* latest_spin = nullptr) const noexcept;
  bool propagate(State6& state, double duration_s, const Vec3& omega) const noexcept;
  bool apply_table_bounce(State6& state, Vec3& omega) const noexcept;
  void prepare_spin() noexcept;
  void append(const BallSample& sample) noexcept;
  void drop_prefix(std::size_t count) noexcept;
  void trim_to_window() noexcept;

  BallPhysics physics_;
  EstimatorConfig config_;
  SpinEstimatorConfig spin_config_;
  SpinEstimate pre_spin_;
  SpinEstimate post_spin_;
  std::array<BallSample, kMaxEstimatorSamples> samples_{};
  std::size_t sample_count_ = 0;
  static constexpr std::size_t kNoBounceIndex =
      std::numeric_limits<std::size_t>::max();
  // Index of the measured local minimum. State propagation is pre-contact
  // through this sample and applies the velocity jump before the next sample.
  std::size_t bounce_index_ = kNoBounceIndex;
  double last_bounce_source_time_s_ =
      -std::numeric_limits<double>::infinity();
  bool bounce_detected_ = false;
  bool flight_bounce_seen_ = false;
  bool post_bounce_only_ = false;
  Vec3 spin_after_contact_ = Vec3::Zero();
  bool spin_after_contact_valid_ = false;
  Vec3 free_flight_spin_ = Vec3::Zero();
  bool free_flight_spin_valid_ = false;

  // Reused scratch space: seven trajectories = baseline + one forward
  // finite-difference trajectory per state component.
  std::array<std::array<Vec3, kMaxEstimatorSamples>, 7> predicted_{};
};

}  // namespace hope_planner_cpp
