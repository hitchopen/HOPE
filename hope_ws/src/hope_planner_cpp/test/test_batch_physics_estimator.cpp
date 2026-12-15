#include "hope_planner_cpp/batch_physics_estimator.hpp"

#include <gtest/gtest.h>

#include <cmath>

namespace hope_planner_cpp {
namespace {

void integrate(Vec3& position, Vec3& velocity, const BallPhysics& physics, double dt) {
  const Vec3 acceleration = -physics.drag_k * velocity.norm() * velocity + physics.gravity;
  position += velocity * dt + 0.5 * acceleration * dt * dt;
  velocity += acceleration * dt;
}

TEST(BatchPhysicsEstimator, RecoversNonRecursivePhysicalStateAtWindowEnd) {
  BallPhysics physics;
  EstimatorConfig config;
  config.window_s = 0.12;
  config.min_span_s = 0.08;
  config.min_samples = 12;
  config.huber_delta_m = 0.01;
  config.robust_iterations = 3;
  BatchPhysicsEstimator estimator(physics, config);

  Vec3 position(1.8, -0.65, 0.75);
  Vec3 velocity(-5.0, 0.40, 1.0);
  double time_s = 10.0;
  constexpr double sensor_dt = 1.0 / 360.0;
  Vec3 last_true_position = position;
  Vec3 last_true_velocity = velocity;
  for (int sample = 0; sample < 44; ++sample) {
    last_true_position = position;
    last_true_velocity = velocity;
    BallSample measurement;
    measurement.source_time_s = time_s;
    measurement.position = position;
    // One 5 cm mocap outlier must be downweighted rather than turning into a
    // persistent recursive state error.
    if (sample == 21) measurement.position.y() += 0.05;
    measurement.sequence = static_cast<std::uint64_t>(sample + 1);
    estimator.push(measurement);
    integrate(position, velocity, physics, sensor_dt);
    time_s += sensor_dt;
  }

  const BallState state = estimator.estimate();
  ASSERT_TRUE(state.valid) << state.reason;
  EXPECT_LT((state.position - last_true_position).norm(), 0.015);
  EXPECT_LT((state.velocity - last_true_velocity).norm(), 0.35);
  EXPECT_EQ(state.reason, "estimate_valid");
  EXPECT_TRUE(std::isfinite(state.residual_rms_m));
}

TEST(BatchPhysicsEstimator, DoesNotRestartForAClockGap) {
  BallPhysics physics;
  EstimatorConfig config;
  config.window_s = 0.15;
  config.min_span_s = 0.08;
  config.min_samples = 8;
  BatchPhysicsEstimator estimator(physics, config);
  Vec3 position(1.5, -0.5, 0.7);
  Vec3 velocity(-3.0, 0.0, 0.5);
  double time_s = 20.0;
  for (int sample = 0; sample < 30; ++sample) {
    BallSample measurement;
    measurement.source_time_s = time_s;
    measurement.position = position;
    estimator.push(measurement);
    const double dt = sample == 12 ? 0.025 : 1.0 / 360.0;
    integrate(position, velocity, physics, dt);
    time_s += dt;
  }
  const BallState state = estimator.estimate();
  ASSERT_TRUE(state.valid) << state.reason;
  EXPECT_GE(state.sample_count, 20U);
}

TEST(BatchPhysicsEstimator, SplitsTheWindowAtBounceLocalMinimum) {
  BallPhysics physics;
  EstimatorConfig config;
  config.window_s = 0.12;
  BatchPhysicsEstimator estimator(physics, config);
  for (int i = 0; i < 12; ++i) {
    BallSample sample;
    sample.source_time_s = 30.0 + i * 0.003;
    sample.position = Vec3(1.0 - 0.01 * i, -0.5, 0.10 - 0.006 * i);
    estimator.push(sample);
  }
  const std::size_t before = estimator.sample_count();
  for (int index = 0; index < 5; ++index) {
    BallSample rising;
    rising.source_time_s = 30.0 + (12 + index) * 0.003;
    rising.position = Vec3(
        0.88 - 0.01 * index, -0.5, 0.040 + 0.010 * index);
    estimator.push(rising);
  }
  EXPECT_TRUE(estimator.bounce_transition_active());
  EXPECT_GT(estimator.sample_count(), before);
  EXPECT_EQ(estimator.sample_count(), before + 5U);
}

TEST(BatchPhysicsEstimator, UsesPreBounceHistoryAsSoonAsBounceIsConfirmed) {
  BallPhysics physics;
  EstimatorConfig config;
  config.window_s = 0.14;
  config.min_span_s = 0.08;
  config.min_samples = 12;
  config.huber_delta_m = 0.01;
  config.recency_half_life_s = 0.0;
  config.robust_iterations = 4;
  BatchPhysicsEstimator estimator(physics, config);

  Vec3 position(1.55, -0.60, 0.145);
  Vec3 velocity(-4.1, 0.35, -1.30);
  constexpr double sensor_dt = 1.0 / 360.0;
  double time_s = 40.0;
  bool bounced = false;
  Vec3 first_post_velocity = Vec3::Zero();
  std::size_t samples_before_first_post = 0;
  for (int sample_index = 0; sample_index < 80; ++sample_index) {
    BallSample measurement;
    measurement.source_time_s = time_s;
    measurement.position = position;
    measurement.sequence = static_cast<std::uint64_t>(sample_index + 1);
    estimator.push(measurement);

    integrate(position, velocity, physics, sensor_dt);
    if (!bounced && position.z() <= 0.02 && velocity.z() < 0.0) {
      position.z() = 0.02;
      const double tangential_speed = velocity.head<2>().norm();
      const double impulse = std::min(
          physics.table_tangential_gain * tangential_speed,
          physics.table_friction_cap_mu * (1.0 + physics.restitution_v) *
              std::abs(velocity.z()));
      if (tangential_speed > 1.0e-12) {
        velocity.head<2>() -=
            (impulse / tangential_speed) * velocity.head<2>();
      }
      velocity.z() = -physics.restitution_v * velocity.z();
      bounced = true;
      first_post_velocity = velocity;
      samples_before_first_post = estimator.sample_count();
    }
    time_s += sensor_dt;
    if (bounced && estimator.bounce_transition_active()) {
      break;
    }
  }

  ASSERT_TRUE(bounced);
  ASSERT_TRUE(estimator.bounce_transition_active());
  const BallState state = estimator.estimate();
  ASSERT_TRUE(state.valid) << state.reason;
  EXPECT_TRUE(state.bounce_transition_used);
  EXPECT_GE(state.pre_bounce_samples, config.min_samples);
  EXPECT_EQ(state.post_bounce_samples, config.bounce_confirmation_samples);
  EXPECT_GT(state.sample_count, samples_before_first_post);
  EXPECT_GT(state.velocity.z(), 0.0);
  EXPECT_LT((state.velocity - first_post_velocity).norm(), 0.75);
}

TEST(BatchPhysicsEstimator, PostBouncePriorIsSwitchedPerEstimateAndOffKeepsTheWait) {
  // The deployed single-flight settings: after the bounce the estimator waits for
  // 24 samples and 0.08 s of the new flight. The switch (packetizer feature
  // bounce_prior, followed by the Planner per packet) fits through the contact
  // meanwhile; switched off again the answer is the wait it was before.
  BallPhysics physics;
  EstimatorConfig config;
  config.window_s = 0.18;
  config.single_flight_only = true;
  config.min_span_s = 0.08;
  config.min_samples = 24;
  config.post_bounce_min_span_s = 0.08;
  BatchPhysicsEstimator estimator(physics, config);
  EXPECT_FALSE(estimator.post_bounce_prior_enabled());

  Vec3 position(1.55, -0.60, 0.145);
  Vec3 velocity(-4.1, 0.35, -1.30);
  constexpr double sensor_dt = 1.0 / 360.0;
  double time_s = 40.0;
  bool bounced = false;
  int samples_after_bounce = 0;
  Vec3 truth_velocity = Vec3::Zero();
  for (int sample_index = 0; sample_index < 120 && samples_after_bounce < 16; ++sample_index) {
    BallSample measurement;
    measurement.source_time_s = time_s;
    measurement.position = position;
    measurement.sequence = static_cast<std::uint64_t>(sample_index + 1);
    estimator.push(measurement);
    truth_velocity = velocity;
    if (bounced) ++samples_after_bounce;

    integrate(position, velocity, physics, sensor_dt);
    if (!bounced && position.z() <= 0.02 && velocity.z() < 0.0) {
      position.z() = 0.02;
      const double tangential_speed = velocity.head<2>().norm();
      const double impulse = std::min(
          physics.table_tangential_gain * tangential_speed,
          physics.table_friction_cap_mu * (1.0 + physics.restitution_v) *
              std::abs(velocity.z()));
      velocity.head<2>() -= (impulse / tangential_speed) * velocity.head<2>();
      velocity.z() = -physics.restitution_v * velocity.z();
      bounced = true;
    }
    time_s += sensor_dt;
  }
  ASSERT_TRUE(bounced);
  ASSERT_EQ(samples_after_bounce, 16);  // 0.042 s of the new flight: past the prior's 0.035 s, short of 0.08 s

  const BallState waiting = estimator.estimate();
  EXPECT_FALSE(waiting.valid);
  EXPECT_EQ(waiting.reason, "post_bounce_segment_not_ready");

  estimator.set_post_bounce_prior_enabled(true);
  const BallState through_bounce = estimator.estimate();
  ASSERT_TRUE(through_bounce.valid) << through_bounce.reason;
  EXPECT_EQ(through_bounce.reason, "post_bounce_prior_fit");
  EXPECT_GT(through_bounce.velocity.z(), 0.0);
  EXPECT_LT((through_bounce.velocity - truth_velocity).norm(), 0.25);

  estimator.set_post_bounce_prior_enabled(false);
  const BallState waiting_again = estimator.estimate();
  EXPECT_FALSE(waiting_again.valid);
  EXPECT_EQ(waiting_again.reason, "post_bounce_segment_not_ready");
}

TEST(BatchPhysicsEstimator, DoesNotResplitOnPostBounceNoiseMinimum) {
  BallPhysics physics;
  EstimatorConfig config;
  config.window_s = 0.30;
  config.bounce_min_reversal_m = 0.0001;
  config.bounce_refractory_s = 0.12;
  BatchPhysicsEstimator estimator(physics, config);
  for (int index = 0; index < 20; ++index) {
    BallSample sample;
    sample.source_time_s = 50.0 + index * 0.003;
    sample.position = Vec3(1.0 - index * 0.01, -0.5, 0.15 - index * 0.006);
    estimator.push(sample);
  }
  for (int index = 0; index < 5; ++index) {
    BallSample rise;
    rise.source_time_s = 50.060 + index * 0.003;
    rise.position = Vec3(
        0.80 - index * 0.01, -0.5, 0.040 + index * 0.006);
    estimator.push(rise);
  }
  ASSERT_TRUE(estimator.bounce_transition_active());
  const std::size_t after_physical_bounce = estimator.sample_count();

  const std::array<double, 7> noisy_z{
      0.055, 0.050, 0.052, 0.056, 0.060, 0.049, 0.047};
  for (std::size_t index = 0; index < noisy_z.size(); ++index) {
    BallSample noisy;
    noisy.source_time_s = 50.075 + static_cast<double>(index) * 0.003;
    noisy.position = Vec3(
        0.76 - static_cast<double>(index) * 0.01, -0.5, noisy_z[index]);
    estimator.push(noisy);
  }

  EXPECT_FALSE(estimator.bounce_detected());
  EXPECT_TRUE(estimator.bounce_transition_active());
  EXPECT_EQ(estimator.sample_count(), after_physical_bounce + noisy_z.size());
}

TEST(BatchPhysicsEstimator, ConfirmsLargeSparseRiseAfterTrackingGap) {
  BallPhysics physics;
  EstimatorConfig config;
  config.window_s = 0.20;
  BatchPhysicsEstimator estimator(physics, config);
  for (int index = 0; index < 22; ++index) {
    BallSample sample;
    sample.source_time_s = 60.0 + index / 360.0;
    sample.position = Vec3(
        1.2 - index * 0.01, -0.4, 0.14 - index * 0.006);
    estimator.push(sample);
  }
  BallSample after_gap;
  after_gap.source_time_s = 60.0 + 21.0 / 360.0 + 0.025;
  after_gap.position = Vec3(0.97, -0.4, 0.090);
  estimator.push(after_gap);

  EXPECT_TRUE(estimator.bounce_detected());
  EXPECT_TRUE(estimator.bounce_transition_active());
  const BallState state = estimator.estimate();
  ASSERT_TRUE(state.valid) << state.reason;
  EXPECT_EQ(state.post_bounce_samples, 1U);
  EXPECT_GT(state.velocity.z(), 0.0);
}

// Recorded 2026-12-14: a serve whose second hop peaks below 0.20 m. Half a
// millimetre of tracker noise at the top made a height minimum there, which
// was taken for the table, and the ball was never played.
TEST(BatchPhysicsEstimator, NoiseAtTheTopOfALowFlightIsNotTheTable) {
  BallPhysics physics;
  EstimatorConfig config;
  config.single_flight_only = true;
  BatchPhysicsEstimator estimator(physics, config);
  Vec3 position(1.5, -0.5, 0.15);
  Vec3 velocity(-3.2, 0.0, 0.80);
  int refused = 0;
  for (int i = 0; i < 60; ++i) {
    BallSample sample;
    sample.source_time_s = 30.0 + i / 360.0;
    sample.position = position;
    sample.position.z() += i % 3 == 0 ? -0.0005 : 0.0003;
    estimator.push(sample);
    integrate(position, velocity, physics, 1.0 / 360.0);
    if (i >= 36 && !estimator.estimate().valid) ++refused;
  }
  EXPECT_EQ(refused, 0);
  EXPECT_FALSE(estimator.bounce_epoch_active());
}

// A ball that clips the net turns upwards well above the table. The flight
// before it must not be fitted together with the flight after it.
TEST(BatchPhysicsEstimator, AClippedNetAboveTheTableStillStartsANewFlight) {
  BallPhysics physics;
  EstimatorConfig config;
  config.single_flight_only = true;
  BatchPhysicsEstimator estimator(physics, config);
  for (int i = 0; i < 80; ++i) {
    const double t = (i - 40) / 360.0;  // contact at t = 0
    BallSample sample;
    sample.source_time_s = 30.0 + t;
    sample.position = Vec3(1.37 - 3.5 * t, -0.5,
                           0.16 + (t < 0 ? -2.0 * t : 1.0 * t) - 4.9 * t * t);
    estimator.push(sample);
  }
  EXPECT_TRUE(estimator.bounce_epoch_active());
}

TEST(BatchPhysicsEstimator, KeepsOneBounceEpochAfterContactLeavesWindow) {
  BallPhysics physics;
  EstimatorConfig config;
  config.window_s = 0.12;
  config.min_span_s = 0.06;
  config.min_samples = 8;
  BatchPhysicsEstimator estimator(physics, config);
  estimator.begin_flight();

  for (int index = 0; index < 24; ++index) {
    BallSample descending;
    descending.source_time_s = 70.0 + index / 360.0;
    descending.position = Vec3(
        1.1 - 0.01 * index, -0.5, 0.16 - 0.005 * index);
    estimator.push(descending);
  }
  for (int index = 0; index < 60; ++index) {
    BallSample rising;
    rising.source_time_s = 70.0 + (24 + index) / 360.0;
    rising.position = Vec3(
        0.86 - 0.007 * index, -0.5, 0.055 + 0.004 * index);
    estimator.push(rising);
  }

  EXPECT_TRUE(estimator.bounce_epoch_active());
  EXPECT_FALSE(estimator.bounce_transition_active());
  const BallState state = estimator.estimate();
  EXPECT_TRUE(state.bounce_epoch_active);
  EXPECT_FALSE(state.bounce_transition_used);
  EXPECT_TRUE(std::isfinite(state.bounce_source_time_s));
  EXPECT_EQ(state.post_bounce_samples, state.sample_count);
}

TEST(BatchPhysicsEstimator, NewFlightClearsBounceEpochButKeepsHistory) {
  BallPhysics physics;
  EstimatorConfig config;
  config.window_s = 0.20;
  BatchPhysicsEstimator estimator(physics, config);
  for (int index = 0; index < 18; ++index) {
    BallSample descending;
    descending.source_time_s = 80.0 + index * 0.003;
    descending.position = Vec3(
        1.0 - index * 0.01, -0.5, 0.14 - index * 0.006);
    estimator.push(descending);
  }
  for (int index = 0; index < 5; ++index) {
    BallSample rising;
    rising.source_time_s = 80.054 + index * 0.003;
    rising.position = Vec3(
        0.82 - index * 0.01, -0.5, 0.046 + index * 0.008);
    estimator.push(rising);
  }
  ASSERT_TRUE(estimator.bounce_epoch_active());
  const auto count = estimator.sample_count();
  estimator.begin_flight();
  EXPECT_FALSE(estimator.bounce_epoch_active());
  EXPECT_FALSE(estimator.bounce_transition_active());
  EXPECT_EQ(estimator.sample_count(), count);
}

TEST(BatchPhysicsEstimator, MeasuredPostContactFitDoesNotImposeNominalImpulse) {
  BallPhysics physics;
  physics.drag_k = 0.0;
  EstimatorConfig config;
  config.post_bounce_min_span_s = 0.04;
  BatchPhysicsEstimator measured(physics, config);
  config.post_bounce_min_span_s = 0.0;
  BatchPhysicsEstimator nominal(physics, config);
  for (int i = -36; i <= 18; ++i) {
    const double t = i / 360.0;
    BallSample s;
    s.source_time_s = 100.0 + t;
    s.position = Vec3(1.0 + (t < 0.0 ? -4.0 : -1.8) * t, -0.5,
                      0.02 + (t < 0.0 ? -3.0 : 2.4) * t - 4.905*t*t);
    measured.push(s);
    nominal.push(s);
    if (i == 9) {
      // Contact evidence alone must not bypass the clean-span/sample budget.
      EXPECT_NE(measured.estimate().reason, "post_bounce_free_flight");
    }
  }
  const auto state = measured.estimate();
  ASSERT_TRUE(state.valid);
  EXPECT_EQ(state.reason, "post_bounce_free_flight");
  EXPECT_TRUE(state.bounce_epoch_active);
  EXPECT_FALSE(state.bounce_transition_used);
  EXPECT_NEAR(state.source_time_s, 100.05, 1e-10);
  EXPECT_NEAR(state.velocity.x(), -1.8, 1e-5);
  EXPECT_NEAR(state.velocity.z(), 2.4-9.81*.05, 1e-5);
  EXPECT_NEAR(state.position.x(), .91, 1e-6);
  EXPECT_LT(state.residual_rms_m, 1e-6);
  EXPECT_GT(std::abs(nominal.estimate().velocity.x()+1.8), .1);
}

TEST(BatchPhysicsEstimator, InvalidPostContactWindowIsRejected) {
  EstimatorConfig config;
  config.post_bounce_min_span_s = .001;
  EXPECT_THROW(BatchPhysicsEstimator(BallPhysics{}, config), std::invalid_argument);
  config.post_bounce_min_span_s = .20;
  EXPECT_THROW(BatchPhysicsEstimator(BallPhysics{}, config), std::invalid_argument);
  config.post_bounce_min_span_s = .04;
  config.post_bounce_exclusion_s = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(BatchPhysicsEstimator(BallPhysics{}, config), std::invalid_argument);
}

}  // namespace
}  // namespace hope_planner_cpp
