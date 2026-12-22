#include "hope_planner_cpp/ball_dynamics.hpp"
#include "hope_planner_cpp/flight_spin.hpp"
#include "hope_planner_cpp/future_contact_predictor.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <cstdint>
#include <vector>

// A ball a player has struck turns, and the turn bends its flight. These tests
// fly balls with the package's own flight model and check that the top / back
// spin fitted to the samples is the one the ball has, that a short track or a
// ball without spin gives none, and that table contacts end or restart the fit.
namespace hope_planner_cpp {
namespace {
constexpr double kHz = 300.0;

Vec3 top_axis(const Vec3& v) { return Vec3(-v.y(), v.x(), 0.0).normalized(); }

// Samples at kHz of a free flight (midpoint steps of 0.1 ms), with uniform noise of the given size.
std::vector<BallSample> fly(Vec3 p, Vec3 v, const Vec3& omega, double seconds, double noise_m,
                            double t0 = 10.0) {
  const BallPhysics physics;
  std::vector<BallSample> out;
  std::uint32_t seed = 12345u;
  const auto uniform = [&seed]() {
    seed = seed * 1664525u + 1013904223u;
    return (static_cast<double>(seed >> 8) / 16777216.0) * 2.0 - 1.0;
  };
  const double h = 1e-4;
  const int per_sample = static_cast<int>(std::lround(1.0 / kHz / h));
  const int samples = static_cast<int>(std::lround(seconds * kHz));
  for (int i = 0; i <= samples; ++i) {
    BallSample s;
    s.source_time_s = t0 + i / kHz;
    s.position = p + noise_m * Vec3(uniform(), uniform(), uniform());
    out.push_back(s);
    for (int k = 0; k < per_sample; ++k) {
      const Vec3 a = ball_acceleration(physics, v, omega);
      const Vec3 vm = v + 0.5 * h * a;
      const Vec3 am = ball_acceleration(physics, vm, omega);
      p += h * vm;
      v += h * am;
    }
  }
  return out;
}

FlightSpinConfig config() {
  FlightSpinConfig c;
  c.enabled = true;
  return c;
}

const Vec3 kStart(2.60, -0.70, 0.30);
const Vec3 kVelocity(-5.0, 0.3, 1.2);

TEST(FlightSpin, MeasuresTopSpin) {
  FlightSpin spin(BallPhysics{}, config());
  for (const auto& s : fly(kStart, kVelocity, 80.0 * top_axis(kVelocity), 0.25, 0.0005)) spin.push(s);
  ASSERT_TRUE(spin.valid());
  EXPECT_NEAR(spin.top_spin_rad_s(), 80.0, 15.0);
  EXPECT_GT(spin.omega_rad_s().normalized().dot(top_axis(kVelocity)), 0.99);
  EXPECT_LT(spin.residual_rms_m(), 0.001);
}

TEST(FlightSpin, MeasuresBackSpin) {
  FlightSpin spin(BallPhysics{}, config());
  for (const auto& s : fly(kStart, kVelocity, -60.0 * top_axis(kVelocity), 0.25, 0.0005)) spin.push(s);
  ASSERT_TRUE(spin.valid());
  EXPECT_NEAR(spin.top_spin_rad_s(), -60.0, 15.0);
}

TEST(FlightSpin, NoSpinGivesNone) {
  FlightSpin spin(BallPhysics{}, config());
  for (const auto& s : fly(kStart, kVelocity, Vec3::Zero(), 0.25, 0.0005)) spin.push(s);
  EXPECT_LT(std::abs(spin.top_spin_rad_s()), 12.0);
  EXPECT_FALSE(spin.valid());  // not significant: the prediction stays as it was
}

// A slow, lightly turning ball (a fed ball) on a noisy track: its bend is inside the noise and nothing is reported.
TEST(FlightSpin, WeakSpinOnANoisyTrackIsNotUsed) {
  FlightSpin spin(BallPhysics{}, config());
  const Vec3 v(-2.8, 0.1, 1.5);
  for (const auto& s : fly(kStart, v, 6.0 * top_axis(v), 0.15, 0.0015)) spin.push(s);
  EXPECT_FALSE(spin.valid());
}

// Side spin bends the flight sideways; it is not fitted and must not come out as top spin.
TEST(FlightSpin, SideSpinIsNotTopSpin) {
  FlightSpin spin(BallPhysics{}, config());
  for (const auto& s : fly(kStart, kVelocity, Vec3(0.0, 0.0, 80.0), 0.25, 0.0005)) spin.push(s);
  if (spin.valid()) { EXPECT_LT(std::abs(spin.top_spin_rad_s()), 15.0); }
}

TEST(FlightSpin, ShortTrackGivesNothing) {
  FlightSpin spin(BallPhysics{}, config());
  for (const auto& s : fly(kStart, kVelocity, 80.0 * top_axis(kVelocity), 0.06, 0.0005)) spin.push(s);
  EXPECT_FALSE(spin.valid());
}

// The ridge: 0.10 s of track with 1 mm of noise must not report a large spin for a ball without one.
TEST(FlightSpin, ShortNoisyTrackStaysSmall) {
  FlightSpin spin(BallPhysics{}, config());
  for (const auto& s : fly(kStart, kVelocity, Vec3::Zero(), 0.11, 0.001)) spin.push(s);
  if (spin.valid()) { EXPECT_LT(std::abs(spin.top_spin_rad_s()), 40.0); }
}

TEST(FlightSpin, ContactOnOurHalfEndsTheFit) {
  FlightSpin spin(BallPhysics{}, config());
  for (const auto& s : fly(kStart, kVelocity, 80.0 * top_axis(kVelocity), 0.25, 0.0005)) spin.push(s);
  ASSERT_TRUE(spin.valid());
  const double before = spin.top_spin_rad_s();
  const std::size_t count = spin.sample_count();
  BallSample contact;
  contact.source_time_s = 10.30;
  contact.position = Vec3(0.60, -0.70, 0.021);
  spin.push(contact);
  // the flight after our bounce is another flight: nothing of it may enter
  for (const auto& s : fly(Vec3(0.55, -0.70, 0.10), Vec3(-3.0, 0.2, 2.0), Vec3::Zero(), 0.15, 0.0005, 10.31)) spin.push(s);
  EXPECT_TRUE(spin.valid());
  EXPECT_DOUBLE_EQ(spin.top_spin_rad_s(), before);
  EXPECT_EQ(spin.sample_count(), count);
}

TEST(FlightSpin, ContactOnTheSendersHalfStartsAgain) {
  FlightSpin spin(BallPhysics{}, config());
  // towards the sender's table
  for (const auto& s : fly(Vec3(3.2, -0.7, 0.35), Vec3(-3.0, 0.0, -0.4), Vec3::Zero(), 0.12, 0.0005)) spin.push(s);
  BallSample contact;
  contact.source_time_s = 10.125;
  contact.position = Vec3(2.40, -0.70, 0.021);
  spin.push(contact);
  EXPECT_FALSE(spin.valid());
  EXPECT_EQ(spin.sample_count(), 0u);
  // the flight to us, with the top spin that bounce gave it
  const Vec3 v(-4.0, 0.2, 2.2);
  for (const auto& s : fly(Vec3(2.35, -0.70, 0.06), v, 90.0 * top_axis(v), 0.22, 0.0005, 10.13)) spin.push(s);
  ASSERT_TRUE(spin.valid());
  EXPECT_NEAR(spin.top_spin_rad_s(), 90.0, 18.0);
}

TEST(FlightSpin, DisabledDoesNothing) {
  FlightSpin spin(BallPhysics{}, FlightSpinConfig{});
  for (const auto& s : fly(kStart, kVelocity, 80.0 * top_axis(kVelocity), 0.25, 0.0005)) spin.push(s);
  EXPECT_FALSE(spin.valid());
  EXPECT_EQ(spin.sample_count(), 0u);
}

// The spin fitted to the flight bends the flight; the table contact stays the calibrated one.
BallState incoming() {
  BallState s;
  s.valid = true;
  s.source_time_s = 100.0;
  s.position = Vec3(1.6, -0.7, 0.30);
  s.velocity = Vec3(-4.5, 0.0, 0.6);
  return s;
}

FutureContactPredictor predictor() {
  FutureContactConfig c;
  c.spin_enabled = true;
  c.magnus_enabled = true;
  c.require_spin_for_future_contact = false;
  PlannerConfig planner;
  planner.adaptive_predict_horizon = true;
  return FutureContactPredictor(BallPhysics{}, planner, {}, c);
}

TEST(FlightSpinPrediction, WithoutACarriedSpinNothingChanges) {
  PlannerConfig planner;
  planner.adaptive_predict_horizon = true;
  const auto expected = TrajectoryPredictor(BallPhysics{}, planner, {}).predict_with_spin(
      incoming(), 0.0, Vec3::Zero(), SpinPhysicsMode::kVenueGripBounceAndMagnus);
  const auto got = predictor().predict(incoming(), 0.0, SpinEstimate{}, CarriedSpin{});
  ASSERT_TRUE(expected.valid);
  ASSERT_TRUE(got.valid);
  EXPECT_DOUBLE_EQ(got.strike_source_time_s, expected.strike_source_time_s);
  EXPECT_DOUBLE_EQ(got.ball_position.z(), expected.ball_position.z());
  // the flight-only mode with no spin is the same prediction
  const auto zero = TrajectoryPredictor(BallPhysics{}, planner, {}).predict_with_spin(
      incoming(), 0.0, Vec3::Zero(), SpinPhysicsMode::kVenueGripBounceFlightSpin);
  EXPECT_DOUBLE_EQ(zero.strike_source_time_s, expected.strike_source_time_s);
  EXPECT_DOUBLE_EQ(zero.ball_position.z(), expected.ball_position.z());
}

TEST(FlightSpinPrediction, TopSpinBendsTheFlightAndLeavesTheContactAlone) {
  const BallState state = incoming();
  CarriedSpin top;
  top.valid = true;
  top.flight_only = true;  // fitted to the flight
  top.omega_rad_s = 100.0 * top_axis(state.velocity);
  const auto plain = predictor().predict(state, 0.0, SpinEstimate{}, CarriedSpin{});
  const auto bent = predictor().predict(state, 0.0, SpinEstimate{}, top);
  ASSERT_TRUE(plain.valid);
  ASSERT_TRUE(bent.valid);
  EXPECT_EQ(bent.predicted_bounces, 1);
  // Top spin pushes the ball down: it lands sooner and nearer the net, and has more of its arc behind it at the
  // plane. The horizontal speed it keeps is the calibrated share (a contact with the spin in it would keep more:
  // that prediction arrives earlier still).
  CarriedSpin measured = top;
  measured.flight_only = false;  // as if measured at a bounce: goes into the contact too
  const auto both = predictor().predict(state, 0.0, SpinEstimate{}, measured);
  ASSERT_TRUE(both.valid);
  EXPECT_NE(bent.ball_position.z(), plain.ball_position.z());
  EXPECT_LT(both.strike_source_time_s, bent.strike_source_time_s);
  EXPECT_NEAR(bent.strike_source_time_s, plain.strike_source_time_s, 0.03);
}

// Once the state fit has seen the bounce on our half the spin of the flight before it is history.
TEST(FlightSpinPrediction, AnObservedBounceSupersedesIt) {
  BallState state = incoming();
  state.position = Vec3(0.5, -0.7, 0.15);
  state.velocity = Vec3(-3.0, 0.0, 1.5);
  state.bounce_epoch_active = true;
  state.bounce_source_time_s = 99.95;
  CarriedSpin top;
  top.valid = true;
  top.flight_only = true;
  top.omega_rad_s = 100.0 * top_axis(state.velocity);
  const auto plain = predictor().predict(state, 0.0, SpinEstimate{}, CarriedSpin{});
  const auto with = predictor().predict(state, 0.0, SpinEstimate{}, top);
  ASSERT_TRUE(plain.valid);
  EXPECT_DOUBLE_EQ(with.strike_source_time_s, plain.strike_source_time_s);
  EXPECT_DOUBLE_EQ(with.ball_position.z(), plain.ball_position.z());
}

// The packetizer's single-flight state fit starts again after the bounce on our half and reports no contact
// (bounce_epoch_active and bounce_transition_used false in every solve of the Gate3 runs of 2026-11-24). There the
// spin fitted before the bounce is not superseded: it bends what is left of the flight and stands as the ball's
// spin at the strike, which the racket target reads. With balls launched with top spin this is what the flag
// changes in Gate3. Pinned so that a change of the state fit's flags does not remove it unnoticed.
TEST(FlightSpinPrediction, WithoutAReportedBounceItStandsAtTheStrike) {
  BallState state = incoming();
  state.position = Vec3(0.5, -0.7, 0.15);
  state.velocity = Vec3(-3.0, 0.0, 1.5);  // rising from the bounce, no bounce flag
  CarriedSpin top;
  top.valid = true;
  top.flight_only = true;
  top.omega_rad_s = 100.0 * top_axis(state.velocity);
  const auto plain = predictor().predict(state, 0.0, SpinEstimate{}, CarriedSpin{});
  const auto with = predictor().predict(state, 0.0, SpinEstimate{}, top);
  ASSERT_TRUE(plain.valid);
  ASSERT_TRUE(with.valid);
  EXPECT_EQ(with.predicted_bounces, 0);
  EXPECT_LT(with.ball_position.z(), plain.ball_position.z());  // top spin pushes the ball down
  EXPECT_NEAR((with.ball_spin_rad_s - top.omega_rad_s).norm(), 0.0, 1e-9);
  EXPECT_NEAR(plain.ball_spin_rad_s.norm(), 0.0, 1e-9);
}

}  // namespace
}  // namespace hope_planner_cpp
