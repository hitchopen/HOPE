#include "hope_planner_cpp/ball_dynamics.hpp"
#include "hope_planner_cpp/batch_physics_estimator.hpp"
#include "hope_planner_cpp/first_bounce_spin.hpp"
#include "hope_planner_cpp/incoming_trajectory.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <vector>

// A served ball bounces on the sender's half first. The spin that bounce gives
// it decides what the bounce on our half does; these tests fly such a ball with
// the package's own flight and table model and check that the packetizer
// measures the spin and that the prediction made before the bounce on our half
// arrives when the ball does.
namespace hope_planner_cpp {
namespace {
constexpr double kHz = 300.0;
constexpr double kHit = 0.15;

CommitPredictionConfig physics() {
  CommitPredictionConfig p;
  p.future_physics = p.observed_physics;
  p.estimator.single_flight_only = true;
  p.estimator.post_bounce_min_span_s = 0.08;
  p.estimator.max_sample_gap_s = 0.02;
  p.future_contact.spin_enabled = true;
  p.future_contact.magnus_enabled = true;
  p.future_contact.require_spin_for_future_contact = false;
  p.planner.adaptive_predict_horizon = true;
  p.planner.x_hit = kHit;
  return p;
}
IncomingTrajectoryConfig config(bool carried) {
  IncomingTrajectoryConfig c;
  c.adaptive.enabled = true;
  c.adaptive.transport_budget_s = 0.03;
  c.estimator_max_sample_gap_s = 0.02;
  c.carried_spin.enabled = carried;
  return c;
}

struct Flight {
  std::vector<BallSample> samples;
  double arrival_s = std::nan("");   // at x = kHit
  Vec3 spin_after_first = Vec3::Zero();
  int bounces = 0;
};

// The ball flown with ball_acceleration / table_contact, sampled at kHz.
Flight fly(Vec3 p, Vec3 v, Vec3 omega = Vec3::Zero()) {
  const BallPhysics physics;
  Flight flight;
  const double h = 1.0e-5;
  double t = 0.0, next = 0.0;
  while (t < 3.0 && p.x() > kHit) {
    if (t + 1e-12 >= next) {
      BallSample s;
      s.source_time_s = 100.0 + t;
      s.source_time_ns = std::llround(s.source_time_s * 1e9);
      s.receipt_wall_ns = s.source_time_ns;
      s.position = p;
      flight.samples.push_back(s);
      next += 1.0 / kHz;
    }
    const Vec3 a = ball_acceleration(physics, v, omega);
    p += v * h + 0.5 * a * h * h;
    v += a * h;
    t += h;
    if (p.z() <= physics.radius && v.z() < 0.0) {
      table_contact(physics, v, omega);
      if (++flight.bounces == 1) flight.spin_after_first = omega;
    }
  }
  flight.arrival_s = 100.0 + t;
  return flight;
}

struct Outcome {
  int packets = 0;
  TrajectorySnapshot packet;
  double predicted_arrival_s = std::nan("");
};

Outcome commit(const Flight& flight, bool carried, double gate_x = std::nan("")) {
  auto c = config(carried);
  c.commit_gate_x = gate_x;
  IncomingTrajectory trajectory(c, physics());
  trajectory.set_prediction_x_hit(kHit);
  Outcome outcome;
  for (const auto& sample : flight.samples) {
    const auto update = trajectory.observe(sample);
    if (update.snapshot_ready) {
      ++outcome.packets;
      outcome.packet = update.snapshot;
    }
  }
  if (outcome.packets == 0) return outcome;
  // What the receiving Planner does with the packet.
  BatchPhysicsEstimator receiver(physics().observed_physics, physics().estimator);
  for (std::size_t i = 0; i < outcome.packet.sample_count; ++i) receiver.push(outcome.packet.samples[i]);
  const auto state = receiver.estimate();
  const FutureContactPredictor predictor(physics().future_physics, physics().planner, {},
                                         physics().future_contact);
  CarriedSpin spin = outcome.packet.carried_spin;
  spin.bounce_source_time_s = std::nan("");  // the wire may not carry the time
  const auto strike = predictor.predict(state, kHit, {}, spin);
  if (state.valid && strike.valid) outcome.predicted_arrival_s = strike.strike_source_time_s;
  return outcome;
}

// Sent from 0.30 m above the far half at 5 m/s, forwards and down, without
// spin: bounces 2.1 m from our edge (0.7 m beyond the net), then 0.5 m from it.
Flight serve() { return fly(Vec3(2.60, -0.6, 0.30), Vec3(-5.0, 0.15, -2.3)); }

TEST(FirstBounceSpin, MeasuresTheSpinOfTheBounceOnTheSendersHalf) {
  const auto flight = serve();
  ASSERT_EQ(flight.bounces, 2);
  CarriedSpinConfig c;
  c.enabled = true;
  FirstBounceSpin spin(physics().observed_physics, physics().estimator, {}, c);
  for (const auto& sample : flight.samples) spin.push(sample);
  ASSERT_TRUE(spin.valid());
  // Top spin of a ball moving towards -x is a negative rate about y.
  EXPECT_LT(flight.spin_after_first.y(), -50.0);
  EXPECT_NEAR(spin.omega_rad_s().y(), flight.spin_after_first.y(),
              0.15 * std::abs(flight.spin_after_first.y()));
  EXPECT_NEAR(spin.omega_rad_s().x(), flight.spin_after_first.x(), 15.0);
}

TEST(FirstBounceSpin, ServeIsCommittedOnTimeWithTheSpinCarried) {
  const auto flight = serve();
  const auto without = commit(flight, false);
  const auto with = commit(flight, true);
  ASSERT_EQ(without.packets, 1);
  ASSERT_EQ(with.packets, 1);
  EXPECT_FALSE(without.packet.carried_spin.valid);
  ASSERT_TRUE(with.packet.carried_spin.valid);
  // Without the spin the ball is expected to lose 0.42 of its speed at our
  // bounce: it is predicted late. With it the prediction is on the ball.
  EXPECT_GT(without.predicted_arrival_s - flight.arrival_s, 0.04);
  EXPECT_NEAR(with.predicted_arrival_s, flight.arrival_s, 0.02);
  // The deadline follows the prediction: the packet leaves earlier, with the
  // reserve the Runner needs (lead 0.35 + transport 0.03 + solve + tick).
  EXPECT_LT(with.packet.one_shot.commit_source_time_s,
            without.packet.one_shot.commit_source_time_s - 0.04);
  EXPECT_GT(flight.arrival_s - with.packet.one_shot.commit_source_time_s, 0.37);
}

TEST(FirstBounceSpin, TheFitStartsAfterTheSendersBounceWhenTheGateIsAheadOfIt) {
  // With the commit gate at the far end the deadline estimator is fed from the
  // launch on. The bounce on the sender's half must not use up the flight's
  // one contact: the packet holds only what came after it.
  const auto flight = serve();
  const auto gated = commit(flight, true, 2.59);
  ASSERT_EQ(gated.packets, 1);
  ASSERT_TRUE(std::isfinite(gated.packet.sender_bounce_source_time_s));
  EXPECT_GT(gated.packet.samples[0].source_time_s, gated.packet.sender_bounce_source_time_s);
  ASSERT_TRUE(gated.packet.carried_spin.valid);
  EXPECT_NEAR(gated.predicted_arrival_s, flight.arrival_s, 0.02);
  EXPECT_GT(flight.arrival_s - gated.packet.one_shot.commit_source_time_s, 0.37);
}

TEST(FirstBounceSpin, DirectBallIsUnchanged) {
  // Over the net without a bounce on the sender's half.
  const auto flight = fly(Vec3(2.4, -0.6, 0.49), Vec3(-3.0, 0.0, 2.2));
  ASSERT_EQ(flight.bounces, 1);
  const auto without = commit(flight, false);
  const auto with = commit(flight, true);
  ASSERT_EQ(with.packets, 1);
  EXPECT_FALSE(with.packet.carried_spin.valid);
  EXPECT_DOUBLE_EQ(with.packet.one_shot.commit_source_time_s,
                   without.packet.one_shot.commit_source_time_s);
  EXPECT_DOUBLE_EQ(with.predicted_arrival_s, without.predicted_arrival_s);
}

TEST(FirstBounceSpin, ABallDroppedOnTheTableCarriesNothing) {
  // A feeder bounces the ball on the table before hitting it: a contact with
  // no speed towards us says nothing about a served ball's spin.
  const auto flight = fly(Vec3(2.4, -0.6, 0.40), Vec3(-0.15, 0.0, -0.5));
  CarriedSpinConfig c;
  c.enabled = true;
  FirstBounceSpin spin(physics().observed_physics, physics().estimator, {}, c);
  for (const auto& sample : flight.samples) spin.push(sample);
  EXPECT_FALSE(spin.valid());
}

TEST(FirstBounceSpin, AnObservedBounceOnOurHalfSupersedesTheCarriedSpin) {
  const auto flight = serve();
  // Everything after the bounce on our half, as a post-bounce packet has it.
  BatchPhysicsEstimator receiver(physics().observed_physics, physics().estimator);
  std::size_t first = 0;
  for (std::size_t i = 1; i + 1 < flight.samples.size(); ++i)
    if (flight.samples[i].position.x() < 1.37 &&
        flight.samples[i].position.z() < flight.samples[i - 1].position.z() &&
        flight.samples[i].position.z() < flight.samples[i + 1].position.z()) first = i;
  ASSERT_GT(first, 0U);
  for (std::size_t i = first > 20 ? first - 20 : 0; i < flight.samples.size(); ++i)
    receiver.push(flight.samples[i]);
  const auto state = receiver.estimate();
  ASSERT_TRUE(state.valid) << state.reason;
  ASSERT_TRUE(state.bounce_epoch_active);
  const FutureContactPredictor predictor(physics().future_physics, physics().planner, {},
                                         physics().future_contact);
  CarriedSpin carried;
  carried.valid = true;
  carried.omega_rad_s = Vec3(0.0, -300.0, 0.0);
  const auto plain = predictor.predict(state, kHit, {});
  const auto with = predictor.predict(state, kHit, {}, carried);
  ASSERT_TRUE(plain.valid);
  EXPECT_DOUBLE_EQ(with.strike_source_time_s, plain.strike_source_time_s);
  EXPECT_DOUBLE_EQ(with.ball_position.z(), plain.ball_position.z());
}
}  // namespace
}  // namespace hope_planner_cpp
