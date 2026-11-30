#include "hope_planner_cpp/ball_dynamics.hpp"
#include "hope_planner_cpp/batch_physics_estimator.hpp"
#include "hope_planner_cpp/incoming_trajectory.hpp"
#include "hope_planner_cpp/own_bounce_spin.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <vector>

// The bounce on our half gives the ball top spin. Without a usable ball
// orientation the flight after it was fitted and predicted as that of a ball
// which does not turn. These tests fly balls with the package's own flight and
// table model, without orientation, and check that the packetizer measures the
// spin of that bounce and that the command made after it is on the ball.
namespace hope_planner_cpp {
namespace {
constexpr double kHz = 300.0;
constexpr double kHit = 0.0;

CommitPredictionConfig physics() {
  CommitPredictionConfig p;
  p.future_physics = p.observed_physics;
  p.estimator.single_flight_only = true;
  p.estimator.spin_enabled = true;  // as the nodes set it: with the Magnus force
  p.estimator.post_bounce_min_span_s = 0.08;
  p.estimator.max_sample_gap_s = 0.02;
  p.estimator.min_samples = 24;
  p.future_contact.spin_enabled = true;
  p.future_contact.magnus_enabled = true;
  p.future_contact.require_spin_for_future_contact = false;
  p.planner.adaptive_predict_horizon = true;
  p.planner.x_hit = kHit;
  return p;
}
IncomingTrajectoryConfig config(bool own, bool first = false, double scale = 1.0) {
  IncomingTrajectoryConfig c;
  c.adaptive.enabled = true;
  c.adaptive.transport_budget_s = 0.03;
  c.estimator_max_sample_gap_s = 0.02;
  c.carried_spin.enabled = first;
  c.own_bounce_spin.enabled = own;
  c.own_bounce_spin.scale = scale;
  return c;
}

struct Flight {
  std::vector<BallSample> samples;
  double arrival_s = std::nan("");  // at x = kHit
  Vec3 arrival = Vec3::Zero();
  std::vector<Vec3> spin_after;     // after each bounce
  std::vector<double> bounce_x;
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
      flight.spin_after.push_back(omega);
      flight.bounce_x.push_back(p.x());
    }
  }
  flight.arrival_s = 100.0 + t;
  flight.arrival = p;
  return flight;
}

struct Outcome {
  int packets = 0;
  TrajectorySnapshot packet;
  StrikeTarget strike;
  BallState state;
};

Outcome commit(const Flight& flight, const IncomingTrajectoryConfig& c) {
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
  // What the receiving Planner does with the packet (planner_node.cpp).
  BatchPhysicsEstimator receiver(physics().observed_physics, physics().estimator);
  for (std::size_t i = 0; i < outcome.packet.sample_count; ++i) receiver.push(outcome.packet.samples[i]);
  if (outcome.packet.carried_spin.valid && outcome.packet.carried_spin.own_bounce)
    receiver.set_free_flight_spin(outcome.packet.carried_spin.omega_rad_s);
  outcome.state = receiver.estimate();
  const FutureContactPredictor predictor(physics().future_physics, physics().planner, {},
                                         physics().future_contact);
  outcome.strike = predictor.predict(outcome.state, kHit, outcome.state.physics_spin,
                                     outcome.packet.carried_spin);
  return outcome;
}

// The standard ball of the Gate3 station scene: 3 m/s from the far half, no
// spin, bounces 0.8 m from our edge and reaches the plane 0.57 s later. Its
// command is made 0.17 s after the bounce.
Flight lob() { return fly(Vec3(2.39, -0.7, 0.4965), Vec3(-3.0, 0.0, 2.17)); }
// A serve: bounces 2.1 m from our edge, then 0.5 m from it.
Flight serve() { return fly(Vec3(2.60, -0.6, 0.30), Vec3(-5.0, 0.15, -2.3)); }

TEST(OwnBounceSpin, MeasuresTheSpinTheBounceOnOurHalfGives) {
  const auto flight = lob();
  ASSERT_EQ(flight.spin_after.size(), 1U);
  ASSERT_LT(flight.bounce_x[0], 1.2);
  // Top spin of a ball moving towards -x is a negative rate about y.
  ASSERT_LT(flight.spin_after[0].y(), -50.0);
  OwnBounceSpinConfig c;
  c.enabled = true;
  OwnBounceSpin spin(physics().observed_physics, physics().estimator, {}, c);
  for (const auto& sample : flight.samples) spin.push(sample);
  ASSERT_TRUE(spin.valid());
  EXPECT_NEAR(spin.omega_rad_s().y(), flight.spin_after[0].y(), 0.10 * std::abs(flight.spin_after[0].y()));
  EXPECT_NEAR(spin.omega_rad_s().x(), 0.0, 10.0);
  // What the ball came with is added, and the share used is the owner's choice.
  EXPECT_NEAR(spin.omega_rad_s(Vec3(0.0, -40.0, 0.0)).y(), spin.change_rad_s().y() - 40.0, 1e-9);
  c.scale = 0.5;
  OwnBounceSpin half(physics().observed_physics, physics().estimator, {}, c);
  for (const auto& sample : flight.samples) half.push(sample);
  ASSERT_TRUE(half.valid());
  EXPECT_NEAR(half.omega_rad_s().y(), 0.5 * spin.omega_rad_s().y(), 1e-9);
}

TEST(OwnBounceSpin, TheCommandAfterTheBounceIsOnTheBall) {
  const auto flight = lob();
  const auto without = commit(flight, config(false));
  const auto with = commit(flight, config(true));
  ASSERT_EQ(without.packets, 1);
  ASSERT_EQ(with.packets, 1);
  ASSERT_TRUE(without.strike.valid);
  ASSERT_TRUE(with.strike.valid);
  // Both are made after the bounce, from the samples that follow it.
  EXPECT_LT(without.packet.samples[0].position.x(), flight.bounce_x[0]);
  EXPECT_FALSE(without.packet.carried_spin.valid);
  ASSERT_TRUE(with.packet.carried_spin.valid);
  EXPECT_TRUE(with.packet.carried_spin.own_bounce);
  EXPECT_FALSE(with.packet.carried_spin.flight_only);
  // Fitted without spin the flight ends too slow: the ball is predicted late,
  // and where it will be at that instant is centimetres off. With the spin the
  // prediction is on the ball.
  EXPECT_GT(without.strike.strike_source_time_s - flight.arrival_s, 0.008);
  EXPECT_NEAR(with.strike.strike_source_time_s, flight.arrival_s, 0.003);
  EXPECT_NEAR(with.strike.ball_position.z(), flight.arrival.z(), 0.004);
  EXPECT_NEAR(with.strike.ball_position.y(), flight.arrival.y(), 0.004);
  // The racket target is solved for the ball's spin at the strike.
  EXPECT_NEAR(with.strike.ball_spin_rad_s.y(), flight.spin_after[0].y(), 0.10 * std::abs(flight.spin_after[0].y()));
  EXPECT_EQ(without.strike.ball_spin_rad_s.y(), 0.0);
  EXPECT_EQ(with.state.physics_spin.reason, "spin_from_velocity_change_at_contact");
  // The deadline follows the better prediction: still the Runner's reserve.
  EXPECT_GT(flight.arrival_s - with.packet.one_shot.commit_source_time_s, 0.37);
}

TEST(OwnBounceSpin, OffIsTheDeployedBehaviour) {
  const auto flight = lob();
  const auto a = commit(flight, config(false));
  IncomingTrajectoryConfig c = config(false);
  c.own_bounce_spin.scale = 0.3;  // not read while disabled
  const auto b = commit(flight, c);
  ASSERT_EQ(a.packets, 1);
  EXPECT_FALSE(b.packet.carried_spin.valid);
  EXPECT_DOUBLE_EQ(a.packet.one_shot.commit_source_time_s, b.packet.one_shot.commit_source_time_s);
  EXPECT_DOUBLE_EQ(a.strike.strike_source_time_s, b.strike.strike_source_time_s);
  EXPECT_DOUBLE_EQ(a.strike.ball_position.z(), b.strike.ball_position.z());
}

TEST(OwnBounceSpin, ACommitBeforeTheBounceIsUnchanged) {
  // Fast and flat: over the net 0.3 s before the plane, committed before it bounces.
  const auto flight = fly(Vec3(2.6, -0.6, 0.30), Vec3(-6.5, 0.0, 0.6));
  ASSERT_EQ(flight.spin_after.size(), 1U);
  const auto without = commit(flight, config(false));
  const auto with = commit(flight, config(true));
  ASSERT_EQ(without.packets, 1);
  ASSERT_EQ(with.packets, 1);
  EXPECT_GT(with.packet.latest_sample()->position.x(), flight.bounce_x[0]);
  EXPECT_FALSE(with.packet.carried_spin.valid);
  EXPECT_DOUBLE_EQ(with.packet.one_shot.commit_source_time_s, without.packet.one_shot.commit_source_time_s);
  EXPECT_DOUBLE_EQ(with.strike.strike_source_time_s, without.strike.strike_source_time_s);
}

TEST(OwnBounceSpin, AServeKeepsItsFirstBounceSpinAndGetsOursAdded) {
  const auto flight = serve();
  ASSERT_EQ(flight.spin_after.size(), 2U);
  ASSERT_GT(flight.bounce_x[0], 1.5);
  ASSERT_LT(flight.bounce_x[1], 1.2);
  // The sender's bounce is not ours: the measurement starts again behind it.
  OwnBounceSpinConfig c;
  c.enabled = true;
  OwnBounceSpin spin(physics().observed_physics, physics().estimator, {}, c);
  for (const auto& sample : flight.samples) spin.push(sample);
  ASSERT_TRUE(spin.valid());
  const Vec3 added = flight.spin_after[1] - flight.spin_after[0];
  EXPECT_NEAR(spin.change_rad_s().y(), added.y(), 12.0);
  // In the packetizer, with a stream, the revisions after our bounce carry the
  // spin of the first bounce plus ours.
  IncomingTrajectoryConfig tc = config(true, true);
  tc.adaptive.stream_period_s = 0.02;
  tc.adaptive.stream_floor_s = 0.04;
  IncomingTrajectory trajectory(tc, physics());
  trajectory.set_prediction_x_hit(kHit);
  TrajectorySnapshot last;
  int packets = 0, own = 0;
  for (const auto& sample : flight.samples) {
    const auto update = trajectory.observe(sample);
    if (!update.snapshot_ready) continue;
    ++packets;
    last = update.snapshot;
    if (last.carried_spin.valid && last.carried_spin.own_bounce) ++own;
  }
  ASSERT_GT(packets, 2);
  ASSERT_GT(own, 0);
  ASSERT_TRUE(last.carried_spin.own_bounce);
  EXPECT_NEAR(last.carried_spin.omega_rad_s.y(), flight.spin_after[1].y(),
              0.15 * std::abs(flight.spin_after[1].y()));
}

TEST(OwnBounceSpin, AServeFirstSeenAtItsFirstBounceIsStillMeasuredAtOurs) {
  // No fit before the sender's bounce: the track starts 20 ms ahead of it.
  const auto flight = serve();
  ASSERT_EQ(flight.spin_after.size(), 2U);
  std::size_t first_bounce = 0;
  for (std::size_t i = 1; i + 1 < flight.samples.size(); ++i)
    if (flight.samples[i].position.x() > 1.5 &&
        flight.samples[i].position.z() < flight.samples[i - 1].position.z() &&
        flight.samples[i].position.z() < flight.samples[i + 1].position.z()) first_bounce = i;
  ASSERT_GT(first_bounce, 6U);
  OwnBounceSpinConfig c;
  c.enabled = true;
  OwnBounceSpin spin(physics().observed_physics, physics().estimator, {}, c);
  for (std::size_t i = first_bounce - 6; i < flight.samples.size(); ++i) spin.push(flight.samples[i]);
  ASSERT_TRUE(spin.valid());
  const Vec3 added = flight.spin_after[1] - flight.spin_after[0];
  EXPECT_NEAR(spin.change_rad_s().y(), added.y(), 12.0);
}

TEST(OwnBounceSpin, AVelocityChangeNoTableMakesIsNotMeasured) {
  // The ball clips the edge and leaves the contact sideways at 3 m/s: more than
  // the friction of a table can give a ball that came down at 3.5 m/s.
  auto flight = lob();
  std::size_t bounce = 0;
  for (std::size_t i = 1; i + 1 < flight.samples.size(); ++i)
    if (flight.samples[i].position.z() < flight.samples[i - 1].position.z() &&
        flight.samples[i].position.z() < flight.samples[i + 1].position.z()) bounce = i;
  ASSERT_GT(bounce, 0U);
  const double t0 = flight.samples[bounce].source_time_s;
  for (std::size_t i = bounce + 1; i < flight.samples.size(); ++i)
    flight.samples[i].position.y() += 3.0 * (flight.samples[i].source_time_s - t0);
  OwnBounceSpinConfig c;
  c.enabled = true;
  OwnBounceSpin spin(physics().observed_physics, physics().estimator, {}, c);
  for (const auto& sample : flight.samples) spin.push(sample);
  EXPECT_FALSE(spin.valid());
}

TEST(OwnBounceSpin, AFitThatWasNotGivenTheSpinStillPredictsWithIt) {
  // A receiver whose estimator was not told (or has no spin model): the spin
  // of the packet bends what is left of the flight and stands at the strike.
  const auto flight = lob();
  const auto with = commit(flight, config(true));
  ASSERT_EQ(with.packets, 1);
  BatchPhysicsEstimator receiver(physics().observed_physics, physics().estimator);
  for (std::size_t i = 0; i < with.packet.sample_count; ++i) receiver.push(with.packet.samples[i]);
  const auto state = receiver.estimate();
  ASSERT_TRUE(state.valid) << state.reason;
  const FutureContactPredictor predictor(physics().future_physics, physics().planner, {},
                                         physics().future_contact);
  const auto plain = predictor.predict(state, kHit, state.physics_spin);
  const auto carried = predictor.predict(state, kHit, state.physics_spin, with.packet.carried_spin);
  ASSERT_TRUE(plain.valid);
  ASSERT_TRUE(carried.valid);
  EXPECT_LT(carried.ball_position.z(), plain.ball_position.z() - 0.01);  // it dips
  EXPECT_DOUBLE_EQ(carried.ball_spin_rad_s.y(), with.packet.carried_spin.omega_rad_s.y());
  EXPECT_EQ(carried.predicted_bounces, 0);
}

TEST(OwnBounceSpin, TheEstimatorForgetsTheSpinWithTheFlight) {
  const auto flight = lob();
  BatchPhysicsEstimator estimator(physics().observed_physics, physics().estimator);
  // The flight after the bounce only, as a packet holds it.
  std::vector<BallSample> after;
  for (const auto& s : flight.samples)
    if (s.position.x() < flight.bounce_x[0] - 0.05) after.push_back(s);
  ASSERT_GT(after.size(), 60U);
  for (std::size_t i = 0; i < 40; ++i) estimator.push(after[i]);
  const auto plain = estimator.estimate();
  estimator.set_free_flight_spin(flight.spin_after[0]);
  const auto spun = estimator.estimate();
  ASSERT_TRUE(plain.valid);
  ASSERT_TRUE(spun.valid);
  // Rising with top spin the ball is pushed on: fitted with the spin the same
  // samples end faster towards us.
  EXPECT_LT(spun.velocity.x(), plain.velocity.x() - 0.02);
  EXPECT_DOUBLE_EQ(spun.physics_spin.omega_rad_s.y(), flight.spin_after[0].y());
  estimator.reset();
  for (std::size_t i = 0; i < 40; ++i) estimator.push(after[i]);
  const auto again = estimator.estimate();
  EXPECT_DOUBLE_EQ(again.velocity.x(), plain.velocity.x());
  EXPECT_EQ(again.physics_spin.omega_rad_s.y(), 0.0);
}
}  // namespace
}  // namespace hope_planner_cpp
