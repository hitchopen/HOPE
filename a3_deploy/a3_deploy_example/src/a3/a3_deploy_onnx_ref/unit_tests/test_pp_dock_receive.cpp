#include <gtest/gtest.h>
#include "a3_pingpong/pp_dock_receive.hpp"

namespace {
using namespace a3_pingpong;
using Status = DockReceiveCheck::Status;
struct DockReceive : ::testing::Test {
  DockReceiveCheck check;
  PpBaseSample s;
  void SetUp() override {
    s.schema = 2;
    s.authoritative = true;
    s.world_frame_id = 42;
    s.calibration_id = 12;
    s.pos << -.58, -.7625, 1.;
    s.receipt_age_s = .01;
    check.SetTarget(s.pos.x(), s.pos.y());
    check.Bind(s);
  }
  Status tick(int i) {
    s.source_wall_s = s.receipt_steady_s = i * .01;
    return check.Observe(&s);
  }
};

TEST_F(DockReceive, RequiresProgressInBothClocksAndNewWindowAfterBlend) {
  for (int i = 0; i < 30; ++i) EXPECT_NE(tick(i), Status::kReady);
  EXPECT_EQ(tick(31), Status::kReady);
  check.ResetWindow();
  EXPECT_EQ(tick(32), Status::kWaiting);
  for (int i = 0; i < 300; ++i) EXPECT_NE(check.Observe(&s), Status::kReady);
  EXPECT_NE(tick(52), Status::kReady);  // gap
  s.receipt_steady_s += .1;
  for (int i = 0; i < 45; ++i) {
    s.source_wall_s += .01;
    s.receipt_steady_s += .0001;
    EXPECT_NE(check.Observe(&s), Status::kReady);
  }
}

TEST_F(DockReceive, RejectsOffTargetMovingHeldAndChangedCalibration) {
  for (int i = 0; i <= 34; ++i) tick(i);
  s.pos.x() += .02;
  EXPECT_EQ(tick(35), Status::kMoving);
  s.pos.x() += .05;
  EXPECT_EQ(tick(36), Status::kOutside);
  EXPECT_FALSE(check.gross_error());
  s.pos.x() += .2;
  EXPECT_EQ(tick(37), Status::kOutside);
  EXPECT_TRUE(check.gross_error());
  s.held_for_policy = true;
  EXPECT_EQ(tick(38), Status::kNoPose);
  s.held_for_policy = false;
  ++s.calibration_id;
  check.Bind(s);
  EXPECT_EQ(tick(39), Status::kWrongFrame);
  --s.calibration_id;
  ++s.world_frame_id;
  EXPECT_EQ(tick(40), Status::kWrongFrame);
}
}  // namespace
