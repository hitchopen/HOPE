#include "a3_pingpong/pp_dock_controller.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>

namespace {

a3_pingpong::DockPose Pose(double x, double y, double yaw, double age = 0.01, bool frame_ok = true) {
  a3_pingpong::DockPose pose;
  pose.x = x;
  pose.y = y;
  pose.yaw = yaw;
  pose.age_s = age;
  pose.valid = true;
  pose.frame_ok = frame_ok;
  return pose;
}

a3_pingpong::DockConfig TestConfig() {
  a3_pingpong::DockConfig cfg;
  cfg.yaw_priority_rad = 10.0;
  return cfg;
}

}  // namespace

TEST(PpDockController, BodyFrameSignsAndYawWrap) {
  using namespace a3_pingpong;
  DockConfig cfg = TestConfig();
  cfg.target_x = 1.0;
  cfg.target_y = 0.0;
  cfg.target_yaw = 0.0;
  PpDockController dock(cfg);
  dock.Begin(0.0);
  const auto ahead = dock.Update(0.0, Pose(0.0, 0.0, 0.0), false, false, false);
  EXPECT_GT(ahead.velocity.x(), 0.0);
  EXPECT_NEAR(ahead.velocity.y(), 0.0, 1e-9);
  EXPECT_NEAR(ahead.velocity.z(), 0.0, 1e-9);

  DockConfig side = TestConfig();
  side.target_x = 1.0;
  side.target_y = 0.0;
  side.target_yaw = M_PI / 2.0;
  PpDockController turned(side);
  turned.Begin(0.0);
  const auto left = turned.Update(0.0, Pose(0.0, 0.0, M_PI / 2.0), false, false, false);
  EXPECT_NEAR(left.velocity.x(), 0.0, 1e-9);
  EXPECT_LT(left.velocity.y(), 0.0);

  DockConfig spin = TestConfig();
  spin.target_x = -0.50;
  spin.target_y = -0.7625;
  PpDockController near_pi(spin);
  near_pi.Begin(0.0);
  const auto yaw = near_pi.Update(0.0, Pose(-0.50, -0.7625, 179.0 * M_PI / 180.0), false, false, false);
  EXPECT_LT(yaw.velocity.z(), 0.0);
  EXPECT_GT(yaw.error_yaw, -M_PI);
  EXPECT_LT(yaw.error_yaw, -M_PI + 0.05);
  EXPECT_EQ(yaw.result, DockResult::kRunning);
}

TEST(PpDockController, SaturatesAndAppliesMinimumSpeed) {
  using namespace a3_pingpong;
  DockConfig cfg = TestConfig();
  cfg.target_x = 0.0;
  cfg.target_y = 0.0;
  PpDockController far(cfg);
  far.Begin(0.0);
  const auto saturated = far.Update(0.0, Pose(-2.0, 0.0, 0.0), false, false, false);
  EXPECT_DOUBLE_EQ(saturated.velocity.x(), cfg.forward_m_s);

  PpDockController creep(cfg);
  creep.Begin(0.0);
  const auto boosted = creep.Update(0.0, Pose(-0.04, 0.0, 0.0), false, false, false);
  EXPECT_NEAR(boosted.velocity.x(), cfg.min_linear_m_s, 1e-9);
}

TEST(PpDockController, HysteresisVerifyRetryTimeoutAndMocap) {
  using namespace a3_pingpong;
  DockConfig cfg = TestConfig();
  cfg.settle_hold_s = 0.25;
  cfg.max_attempts = 3;
  cfg.timeout_s = 45.0;
  PpDockController dock(cfg);
  const auto target = Pose(cfg.target_x, cfg.target_y, cfg.target_yaw);
  dock.Begin(0.0);
  EXPECT_EQ(dock.Update(0.0, target, false, true, true).phase, DockPhase::kSettle);
  EXPECT_EQ(dock.Update(0.1, Pose(cfg.target_x + 0.04, cfg.target_y, 0.0), false, true, true).phase,
            DockPhase::kSettle);
  EXPECT_EQ(dock.Update(0.2, Pose(cfg.target_x + 0.06, cfg.target_y, 0.0), false, true, true).phase,
            DockPhase::kAlign);

  PpDockController verify(cfg);
  verify.Begin(0.0);
  verify.Update(0.0, target, false, true, true);
  verify.Update(0.0, target, false, true, true);
  EXPECT_EQ(verify.Update(0.25, target, false, true, true).result, DockResult::kRunning);
  const auto checked = verify.Update(0.95, target, false, true, true);
  EXPECT_EQ(checked.phase, DockPhase::kDone);
  EXPECT_EQ(checked.result, DockResult::kDone);

  PpDockController retries(cfg);
  retries.Begin(0.0);
  EXPECT_EQ(retries.Update(0.0, target, true, true, true).phase, DockPhase::kEntry);
  const auto drifted = Pose(cfg.target_x + 0.04, cfg.target_y, 0.0);
  auto FailOnce = [&](double settle_time) {
    retries.Update(settle_time, target, false, true, true);
    retries.Update(settle_time, drifted, false, true, true);
    return retries.Update(settle_time + 1.8, drifted, false, true, true);
  };
  auto again = FailOnce(0.25);
  EXPECT_EQ(again.phase, DockPhase::kAlign);
  EXPECT_EQ(again.attempt, 1);
  again = FailOnce(2.5);
  EXPECT_EQ(again.attempt, 2);
  again = FailOnce(4.5);
  EXPECT_EQ(again.phase, DockPhase::kFailed);
  EXPECT_EQ(again.reason, DockReason::kAttemptsExhausted);

  PpDockController expired(cfg);
  expired.Begin(0.0);
  const auto timeout = expired.Update(45.01, target, false, false, false);
  EXPECT_EQ(timeout.reason, DockReason::kTimeout);

  PpDockController stale(cfg);
  stale.Begin(0.0);
  EXPECT_EQ(stale.Update(0.0, Pose(cfg.target_x, cfg.target_y, 0.0, 0.2), false, false, false).reason,
            DockReason::kMocapStale);
  PpDockController blind(cfg);
  blind.Begin(0.0);
  DockPose invalid = target;
  invalid.valid = false;
  EXPECT_EQ(blind.Update(0.0, invalid, false, false, false).reason, DockReason::kMocapInvalid);
  PpDockController frame(cfg);
  frame.Begin(0.0);
  EXPECT_EQ(frame.Update(0.0, Pose(cfg.target_x, cfg.target_y, 0.0, 0.01, false), false, false, false).reason,
            DockReason::kWrongFrame);
}

TEST(PpDockController, AcceptsTwoMetreFullTurnAndRejectsPastThreeMetres) {
  using namespace a3_pingpong;
  DockConfig cfg = TestConfig();
  PpDockController accepted(cfg);
  accepted.Begin(0.0);
  const auto far = accepted.Update(0.0, Pose(cfg.target_x - 2.0, cfg.target_y, M_PI), false, false, false);
  EXPECT_EQ(far.result, DockResult::kRunning);
  EXPECT_NEAR(far.distance, 2.0, 1e-9);
  EXPECT_NE(far.velocity.z(), 0.0);

  PpDockController rejected(cfg);
  rejected.Begin(0.0);
  const auto too_far = rejected.Update(0.0, Pose(cfg.target_x - 3.1, cfg.target_y, 0.0), false, false, false);
  EXPECT_EQ(too_far.phase, DockPhase::kFailed);
  EXPECT_EQ(too_far.reason, DockReason::kStartTooFar);
  EXPECT_TRUE(too_far.velocity.isZero());
}

TEST(PpDockController, NearGoalDrivesThroughToleranceAndBoostsOnlyWhenProgressStalls) {
  using namespace a3_pingpong;
  auto cfg = TestConfig();
  cfg.capture_position_m = 0.02;
  cfg.position_tolerance_m = 0.05;
  cfg.reopen_position_m = 0.15;
  for (double sign : {-1.0, 1.0}) {
    PpDockController dock(cfg);
    dock.Begin(0.0);
    for (int tick = 0; tick <= 1200; ++tick) {
      const double t = 0.002 * tick;
      const auto pose = Pose(cfg.target_x + sign * 0.043, cfg.target_y, 0.0);
      const auto out = dock.Update(t, pose, false, false, false, std::fmod(t, 1.0));
      ASSERT_EQ(out.phase, DockPhase::kAlign);
      ASSERT_LT(sign * out.velocity.x(), 0.0);
      ASSERT_LE(std::abs(out.velocity.x()), std::max(cfg.forward_m_s, cfg.backward_m_s));
      if (t < 1.0) EXPECT_NEAR(std::abs(out.velocity.x()), cfg.min_linear_m_s, 1e-8);
      if (t > 2.1) EXPECT_GT(std::abs(out.velocity.x()), cfg.min_linear_m_s);
    }
    dock.Begin(3.0);
    EXPECT_NEAR(std::abs(dock.Update(3.0, Pose(cfg.target_x + sign * 0.043, cfg.target_y, 0.0),
                                    false, false, false, 0.12).velocity.x()), cfg.min_linear_m_s, 1e-8);
  }
}

TEST(PpDockController, BrakesAtRepeatableGaitPhaseAndVerifiesRawQuietPose) {
  using namespace a3_pingpong;
  auto cfg = TestConfig();
  cfg.capture_position_m = 0.02;
  cfg.position_tolerance_m = 0.05;
  cfg.reopen_position_m = 0.15;
  PpDockController dock(cfg);
  dock.Begin(0.0);
  const auto center = Pose(cfg.target_x, cfg.target_y, cfg.target_yaw);
  for (int tick = 0; tick < 550; ++tick) {
    const double t = 0.002 * tick;
    const auto pose = Pose(cfg.target_x + 0.008 * std::sin(6.28 * t), cfg.target_y, 0.0);
    ASSERT_EQ(dock.Update(t, pose, false, false, false, 0.75).phase, DockPhase::kAlign);
  }
  const auto brake = dock.Update(1.1, center, false, false, false, 0.12);
  EXPECT_EQ(brake.phase, DockPhase::kSettle);
  EXPECT_TRUE(brake.velocity.isZero());
  dock.Update(1.2, center, false, true, true, 0.5);
  dock.Update(1.9, center, false, true, false, 0.5); // A fresh quiet interval is required.
  dock.Update(2.0, center, false, true, true, 0.5);
  EXPECT_EQ(dock.Update(2.1, center, false, true, true, 0.5).result, DockResult::kRunning);
  EXPECT_EQ(dock.Update(2.95, center, false, true, true, 0.5).result, DockResult::kDone);
}

TEST(PpDockController, CorrectsMeasuredLandingAndResetsItOnNewRequest) {
  using namespace a3_pingpong;
  auto cfg = TestConfig();
  cfg.capture_position_m = 0.02;
  cfg.position_tolerance_m = 0.05;
  cfg.reopen_position_m = 0.15;
  PpDockController dock(cfg);
  dock.Begin(0.0);
  const auto center = Pose(cfg.target_x, cfg.target_y, 0.0);
  const auto landed = Pose(cfg.target_x + 0.044, cfg.target_y, 0.0);
  for (int i = 0; i < 500; ++i) dock.Update(i * 0.002, center, false, false, false, 0.7);
  ASSERT_EQ(dock.Update(1.0, center, false, false, false, 0.12).phase, DockPhase::kSettle);
  dock.Update(1.2, landed, false, true, true, 0.5);
  // First in-band landing is near its outer edge; use it to correct one more step.
  ASSERT_EQ(dock.Update(3.15, landed, false, true, true, 0.5).phase, DockPhase::kAlign);
  for (int i = 0; i < 500; ++i) dock.Update(3.2 + i * 0.002, center, false, false, false, 0.7);
  const auto adjusted = dock.Update(4.2, center, false, false, false, 0.12);
  EXPECT_EQ(adjusted.phase, DockPhase::kAlign);
  EXPECT_LT(adjusted.velocity.x(), 0.0);
  dock.Begin(5.0);
  EXPECT_EQ(dock.Update(5.0, center, false, true, true, 0.5).phase, DockPhase::kSettle);
}

TEST(PpDockController, LeavingToleranceDuringVerificationNeverSucceedsOnTheNextQuietSample) {
  using namespace a3_pingpong;
  auto cfg = TestConfig();
  cfg.position_tolerance_m = 0.05;
  cfg.reopen_position_m = 0.15;
  cfg.max_attempts = 1;
  PpDockController dock(cfg);
  dock.Begin(0.0);
  const auto center = Pose(cfg.target_x, cfg.target_y, 0.0);
  ASSERT_EQ(dock.Update(0., center, false, true, true).phase, DockPhase::kSettle);
  dock.Update(0.01, center, false, true, true);
  dock.Update(0.05, Pose(cfg.target_x + 0.065, cfg.target_y, 0.0), false, true, true);
  const auto recovered = dock.Update(0.4, center, false, true, true);
  EXPECT_EQ(recovered.result, DockResult::kRunning);
  EXPECT_TRUE(recovered.velocity.isZero());
  EXPECT_EQ(dock.Update(1.2, center, false, true, true).result, DockResult::kRunning);
  EXPECT_EQ(dock.Update(1.31, center, false, true, true).result, DockResult::kDone);
}

TEST(PpDockController, LeavesMeasuredRoomForTheStandHandoff) {
  using namespace a3_pingpong;
  auto cfg = TestConfig();
  cfg.max_attempts = 1;
  PpDockController dock(cfg);
  dock.Begin(0.0);
  const auto center = Pose(cfg.target_x, cfg.target_y, 0.0);
  const auto edge = Pose(cfg.target_x + 0.029, cfg.target_y, 0.0);
  ASSERT_EQ(dock.Update(0.0, center, false, true, true).phase, DockPhase::kSettle);
  dock.Update(0.1, edge, false, true, true);
  EXPECT_EQ(dock.Update(0.5, edge, false, true, true).result, DockResult::kRunning);
  EXPECT_EQ(dock.Update(1.8, edge, false, true, true).reason, DockReason::kAttemptsExhausted);
}

TEST(PpDockController, MeasuresTravelBetweenStancesAndResetsLearnedBias) {
  using namespace a3_pingpong;
  auto cfg = TestConfig();
  cfg.reopen_position_m = 0.15;
  cfg.position_tolerance_m = cfg.capture_position_m = 0.02;
  for (const double sign : {-1.0, 1.0}) {
    PpDockController dock(cfg);
    const auto stuck = Pose(cfg.target_x - sign * 0.07, cfg.target_y, 0.0);
    dock.Begin(0.0);
    const double first = dock.Update(0.0, stuck, false, true, true, 0.5).velocity.x();
    ASSERT_GT(first * sign, 0.0);
    for (int tick = 1; tick < 375; ++tick) {
      const auto walking = dock.Update(tick * 0.002, stuck, false, false, false, 0.4);
      ASSERT_NEAR(walking.velocity.x(), first, 1e-9);
    }
    auto stopped = dock.Update(0.75, stuck, false, false, false, 0.4);
    ASSERT_EQ(stopped.phase, DockPhase::kSettle);
    ASSERT_TRUE(stopped.velocity.isZero());
    dock.Update(1.0, stuck, false, true, true, 0.5);
    ASSERT_EQ(dock.Update(2.8, stuck, false, true, true, 0.5).attempt, 1);
    const double second = dock.Update(2.802, stuck, false, true, true, 0.5).velocity.x();
    EXPECT_GT(sign * second, sign * first);
    EXPECT_LE(std::abs(second), sign > 0 ? cfg.forward_m_s : cfg.backward_m_s);
    dock.Begin(10.0);
    EXPECT_NEAR(dock.Update(10.0, stuck, false, true, true, 0.5).velocity.x(), first, 1e-9);
    dock.RequestStop();
    EXPECT_TRUE(dock.Update(10.1, stuck, false, false, false, 0.6).velocity.isZero());
  }
}

TEST(PpDockController, StalledWalkStopsToMeasureInsteadOfSteppingUntilTimeout) {
  using namespace a3_pingpong;
  auto cfg = TestConfig();
  cfg.position_tolerance_m = cfg.capture_position_m = 0.02;
  cfg.reopen_position_m = 0.15;
  PpDockController dock(cfg);
  dock.Begin(0.0);
  bool measured = false;
  for (int i = 0; i < 4000; ++i) {
    const double t = i * 0.002;
    const double phase = std::fmod(t, 1.0);
    const auto sway = Pose(cfg.target_x + 0.06, cfg.target_y + 0.025 * std::sin(2 * M_PI * phase), 0);
    const auto out = dock.Update(t, sway, false, false, false, phase);
    if (out.phase == DockPhase::kSettle) {
      EXPECT_GT(t, 2.0);
      EXPECT_TRUE(out.velocity.isZero());
      EXPECT_EQ(out.result, DockResult::kRunning);
      measured = true;
      break;
    }
  }
  EXPECT_TRUE(measured);
}

TEST(PpDockController, InvalidMeasurementDuringCorrectionFailsClosed) {
  using namespace a3_pingpong;
  auto cfg = TestConfig();
  cfg.reopen_position_m = 0.15;
  PpDockController dock(cfg);
  dock.Begin(0.0);
  dock.Update(0.0, Pose(cfg.target_x + 0.07, cfg.target_y, 0.0), false, true, true, 0.5);
  const auto stopped = dock.Update(0.002, Pose(std::nan(""), cfg.target_y, 0.0), false, false, false, 0.5);
  EXPECT_EQ(stopped.reason, DockReason::kMocapInvalid);
  EXPECT_TRUE(stopped.velocity.isZero());
}

TEST(PpDockController, StopAndYamlDefaults) {
  using namespace a3_pingpong;
  PpDockController dock(TestConfig());
  dock.Begin(0.0);
  dock.RequestStop();
  const auto stopped = dock.Update(0.1, Pose(0.0, 0.0, 0.0), false, false, false);
  EXPECT_EQ(stopped.reason, DockReason::kStopped);
  EXPECT_TRUE(stopped.velocity.isZero());

  const auto path = std::filesystem::path(__FILE__).parent_path() / "../../../../assets/a3_runtime/dock/dock.yaml";
  const DockConfig loaded = LoadDockConfig(path.lexically_normal().string());
  EXPECT_DOUBLE_EQ(loaded.target_x, -0.50);
  EXPECT_DOUBLE_EQ(loaded.target_y, -0.7625);
  EXPECT_DOUBLE_EQ(loaded.target_yaw, 0.0);
  EXPECT_DOUBLE_EQ(loaded.timeout_s, 45.0);
  EXPECT_DOUBLE_EQ(loaded.max_start_distance_m, 1.5);  // first-hardware cap
  EXPECT_EQ(loaded.max_attempts, 5);
  EXPECT_GT(loaded.approach_distance_m, 0.0);
  EXPECT_LT(loaded.position_tolerance_m, loaded.reopen_position_m);
}

TEST(PpDockController, SteersTowardTheTargetBeforeTheFinalYaw) {
  using namespace a3_pingpong;
  DockConfig cfg = TestConfig();
  cfg.yaw_priority_rad = 0.60;
  cfg.approach_distance_m = 0.45;
  cfg.target_x = -0.50;
  cfg.target_y = -0.7625;
  cfg.target_yaw = 0.0;
  PpDockController far(cfg);
  far.Begin(0.0);
  const auto backed = far.Update(0.0, Pose(0.10, cfg.target_y, 1.2), false, false, false);
  EXPECT_GT(backed.velocity.z(), 0.0);
  EXPECT_NEAR(backed.velocity.x(), 0.0, 1e-9);
  EXPECT_NEAR(backed.velocity.y(), 0.0, 1e-9);

  PpDockController near(cfg);
  near.Begin(0.0);
  const auto spin = near.Update(0.0, Pose(cfg.target_x - 0.20, cfg.target_y, M_PI), false, false, false);
  EXPECT_NE(spin.velocity.z(), 0.0);
  EXPECT_NEAR(spin.velocity.x(), 0.0, 1e-9);
}

TEST(PpDockController, ConsoleTuningWireIsBoundedAndPersists) {
  using namespace a3_pingpong;
  const DockConfig base;
  const std::vector<double> ok = {1, 42, 7, -0.45, -0.70, 0.1, 0.08, 0.07, 0.25, 0.12, 0.12, 0.4, 2.0};
  const auto tuned = DockConfigFromWire(base, ok);
  ASSERT_TRUE(tuned.has_value());
  EXPECT_DOUBLE_EQ(tuned->target_x, -0.45);
  EXPECT_DOUBLE_EQ(tuned->position_tolerance_m, 0.08);
  EXPECT_DOUBLE_EQ(tuned->max_start_distance_m, 2.0);
  EXPECT_LE(tuned->capture_position_m, tuned->position_tolerance_m);
  EXPECT_LT(tuned->position_tolerance_m, tuned->reopen_position_m);
  EXPECT_LT(tuned->yaw_tolerance_rad, tuned->reopen_yaw_rad);
  std::string why;
  for (int index : {6, 8, 11, 12, 3}) {
    auto bad = ok;
    bad[index] = index == 3 ? 9.0 : 99.0;
    EXPECT_FALSE(DockConfigFromWire(base, bad, &why).has_value()) << index;
  }
  auto nan = ok; nan[4] = std::nan("");
  EXPECT_FALSE(DockConfigFromWire(base, nan).has_value());
  EXPECT_FALSE(DockConfigFromWire(base, {1, 42, 7}).has_value());
  PpDockController dock(base);
  dock.SetConfig(*tuned);
  EXPECT_DOUBLE_EQ(dock.config().target_y, -0.70);

  const auto dir = std::filesystem::temp_directory_path() / "pp_dock_tune_test";
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);
  const auto path = (dir / "dock.yaml").string();
  { std::ofstream(path) << DockConfigYaml(base); }
  ASSERT_TRUE(SaveDockConfig(path, *tuned));
  const auto reloaded = LoadDockConfig(path);
  EXPECT_DOUBLE_EQ(reloaded.target_x, -0.45);
  EXPECT_DOUBLE_EQ(reloaded.lateral_m_s, 0.12);
  EXPECT_EQ(reloaded.max_attempts, base.max_attempts);
  EXPECT_TRUE(std::filesystem::exists(dir / "dock.yaml.orig"));
  EXPECT_DOUBLE_EQ(LoadDockConfig((dir / "dock.yaml.orig").string()).target_x, base.target_x);
  std::filesystem::remove_all(dir);
}
