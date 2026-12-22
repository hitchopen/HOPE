#include "a3_pingpong/pp_arm_guidance.hpp"
#include <gtest/gtest.h>

namespace a3_pingpong {
TEST(ArmGuidance, SustainedDeflectionMovesOnlyThatJointAndResetRecaptures) {
  robot_io::RobotState state;
  state.q = state.dq = Eigen::VectorXd::Zero(31);
  state.imu_quat_wxyz = {1, 0, 0, 0};
  HumanLike25Parameters p;
  p.lower = Eigen::VectorXd::Constant(31, -1);
  p.upper = Eigen::VectorXd::Constant(31, 1);
  p.kp = Eigen::VectorXd::Constant(31, 40);
  p.kd = Eigen::VectorXd::Constant(31, 3);
  p.torque = Eigen::VectorXd::Constant(31, 24);
  ArmGuidance guidance;
  robot_io::RobotCommand cmd;
  auto step = [&]() {
    cmd.q_des = cmd.dq_des = cmd.tau_ff = Eigen::VectorXd::Constant(31, .11);
    cmd.kp = p.kp;
    cmd.kd = p.kd;
    guidance.Apply(state, p, .002, cmd);
  };
  step();
  for (int pulse = 0; pulse < 5; ++pulse) {
    state.q[8] = .20;
    for (int i = 0; i < 25; ++i) step();
    state.q[8] = 0;
    step();
  }
  EXPECT_EQ(cmd.q_des[8], 0);
  state.q[8] = .31;
  for (int i = 0; i < 500; ++i) step();
  EXPECT_GT(cmd.q_des[8], .20);
  EXPECT_LT(cmd.q_des[8], .31); // Residual spring holds the load after guiding.
  // Constant gravity-like motion never lets the reference ratchet forever.
  guidance.Reset();
  state.q[8] = 0;
  step();
  for (int i = 0; i < 2500; ++i) {
    state.q[8] = cmd.q_des[8] + .16;
    state.dq[8] = .30;
    step();
  }
  EXPECT_LE(cmd.q_des[8], .350001);
  const double stopped = cmd.q_des[8];
  for (int i = 0; i < 500; ++i) step();
  EXPECT_DOUBLE_EQ(cmd.q_des[8], stopped);
  EXPECT_EQ(cmd.q_des[15], 0);
  EXPECT_EQ(cmd.q_des[19], .11);
  EXPECT_EQ(cmd.tau_ff[19], .11);
  guidance.Reset();
  state.q[8] = -.1;
  step();
  EXPECT_DOUBLE_EQ(cmd.q_des[8], -.1);
  state.q[8] = 1.4;
  state.dq[8] = 50;
  for (int i = 0; i < 1000; ++i) step();
  EXPECT_LE(cmd.q_des[8], p.upper[8]);
  const double tau = cmd.tau_ff[8] + cmd.kp[8]*(cmd.q_des[8]-state.q[8]) - cmd.kd[8]*state.dq[8];
  EXPECT_LE(std::abs(tau), p.torque[8] + 1e-9);
  state.imu_quat_wxyz.setZero();
  EXPECT_THROW(step(), std::runtime_error);
}
} // namespace a3_pingpong
