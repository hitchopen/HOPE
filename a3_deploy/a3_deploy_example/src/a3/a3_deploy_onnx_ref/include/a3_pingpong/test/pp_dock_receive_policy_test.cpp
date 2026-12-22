// Standalone offline probe for the recorded receive policy and deploy.yaml.
#include <cassert>
#include <chrono>
#include <thread>
#include "a3_pingpong/pp_policy.hpp"

using namespace a3_pingpong;
int main(int argc, char** argv) {
  if (argc != 3) return 2;
  PpPolicyConfig cfg;
  cfg.deploy_cfg_path = argv[2];
  cfg.planner_mode = cfg.policy_native = cfg.shared_session_home = cfg.single_swing = true;
  cfg.loc_mode = LocMode::kExternalBase;
  PpPolicy policy(argv[1], cfg);
  auto base = std::make_shared<PpBasePoseInput>();
  policy.SetBasePoseInput(base);
  policy.SetRacketInput(std::make_shared<PpRacketTargetInput>(policy.expected_planner_wire_schema()));
  std::vector<double> receipt;
  policy.SetSessionHomePublisher([&](const auto& wire) { receipt = wire; });
  robot_io::RobotState state;
  state.q = to_sdk_order(policy.onnx().default_q(), policy.isaac_to_sdk());
  state.dq = Eigen::VectorXd::Zero(31);
  state.imu_quat_wxyz = Vec4(1, 0, 0, 0);
  state.imu_gyro = Vec3::Zero();
  robot_io::RobotCommand command;
  unsigned tick = 0;
  auto feed = [&](double x) {
    const double now = PpNowWallSec(), sec = std::floor(now);
    base->SetFromFlat({2, 1, double(++tick), sec, std::floor((now-sec)*1e9),
        x, -.7625, .95, 1, 0, 0, 0, 1, double(kV17RequiredBaseFlags), 7, 8});
  };
  DockReceiveCheck check;
  check.SetTarget(-.58, -.7625);
  feed(-.58);
  PpBaseSample s;
  assert(base->Latest(s, .06, true));
  check.Bind(s);
  feed(-.45);
  assert(policy.ComputeCommand(tick, state, command));
  const auto previous_epoch = policy.session_home_unsafe().epoch;
  assert(previous_epoch && !receipt.empty());
  receipt.clear();
  policy.rearm_yaw_align();
  bool released = false;
  double stable_start = 0.;
  for (int i = 0; i < 90; ++i) {
    // First settle during blending, then move 7 cm forward. Only the later
    // stable, slightly displaced pose can become the measured session HOME.
    const bool blending = i < 20;
    const double x = blending ? -.58 : i < 30 ? -.51 : -.57;
    policy.set_dock_receive_check(&check, blending);
    if (i == 30) stable_start = PpNowSteadySec();
    feed(x);
    assert(policy.ComputeCommand(tick, state, command));
    assert(policy.level() == 0);
    if (i == 25) {
      // The recorded field actor observes the 7 cm return toward D during HOLD.
      assert(std::abs(policy.last_obs_unsafe()[101] + .07) < 1e-5);
      assert(std::abs(policy.last_obs_unsafe()[102]) < 1e-5);
    }
    if (!receipt.empty()) {
      assert(i >= 30 && PpNowSteadySec() - stable_start >= DockReceiveCheck::window_s);
      assert(check.status == DockReceiveCheck::Status::kReady && policy.dock_receive_ready());
      const auto& home = policy.session_home_unsafe();
      assert(home.epoch > previous_epoch && home.x == -.57 && home.y == -.7625);
      assert(home.calibration_id == 7 && home.world_id == 8);
      released = true;
      break;
    }
    assert(!policy.dock_receive_ready());
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  assert(released);
  policy.set_dock_receive_check(nullptr, false);
  policy.set_mode_handoff_hold(false);
  feed(-.48);
  assert(policy.ComputeCommand(tick, state, command));
  assert(policy.session_home_unsafe().x == -.57);
  std::puts("PASS delayed measured HOME in native receive policy");
}
