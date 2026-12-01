#include "a3_pingpong/pp_runner_control.hpp"

#include "gtest/gtest.h"

namespace {

using a3_pingpong::LocalRole;
using a3_pingpong::PpRunnerControl;
using a3_pingpong::RunnerAction;
using a3_pingpong::RunnerActionReason;
using a3_pingpong::RunnerActionResult;
using a3_pingpong::RunnerMode;

void SetRole(PpRunnerControl& control, RunnerAction action,
             LocalRole expected) {
  ASSERT_TRUE(control.Enqueue({1, action, true}));
  const auto decisions = control.ProcessPending(false, false);
  ASSERT_EQ(decisions.size(), 1U);
  ASSERT_EQ(decisions.front().result, RunnerActionResult::kApplied);
  ASSERT_EQ(control.local_role(), expected);
}

TEST(PpRunnerControl, MocapOnlyPlayDoesNotRequireAnyOperatorEcho) {
  PpRunnerControl control(RunnerMode::kPdStand, 42, "mocap-only");
  control.RequireMocap(true);
  SetRole(control, RunnerAction::kSetReceiver, LocalRole::kReceiver);
  ASSERT_FALSE(control.ObserveMocap(true));
  ASSERT_TRUE(control.Enqueue({2, RunnerAction::kEnterMotion, true}));
  auto decisions = control.ProcessPending(false, false);
  ASSERT_EQ(decisions.size(), 1U);
  ASSERT_EQ(decisions.front().result, RunnerActionResult::kApplied);
  for (int tick = 0; tick < 2000; ++tick) {
    EXPECT_FALSE(control.ObserveOperatorHeartbeat(false, false));
    EXPECT_FALSE(control.ObserveMocap(true));
  }
  EXPECT_EQ(control.mode(), RunnerMode::kMotion);
  EXPECT_FALSE(control.PlayStopRequested());
  EXPECT_EQ(control.EncodeMocapSafety()[10], 0.);
  EXPECT_EQ(control.EncodeMocapSafety()[14], 0.);
  EXPECT_TRUE(control.ObserveMocap(false));
  EXPECT_EQ(control.mode(), RunnerMode::kPdStand);
  EXPECT_EQ(control.EncodeMocapSafety()[6], 1.);
}

TEST(PpRunnerControl, MocapOnlyServeCompletionNeedsNoOperatorEcho) {
  PpRunnerControl control(RunnerMode::kServe, 42, "mocap-only");
  control.RequireMocap(true);
  EXPECT_FALSE(control.ObserveMocap(true));
  EXPECT_FALSE(control.ObserveOperatorHeartbeat(false, false));
  EXPECT_TRUE(control.CompleteServe());
  EXPECT_EQ(control.mode(), RunnerMode::kMotion);
  control.SetRuntimeMode(RunnerMode::kServe);
  EXPECT_TRUE(control.ObserveMocap(false));
  EXPECT_TRUE(control.PlayStopRequested());
  EXPECT_TRUE(control.CompleteServe());
  EXPECT_EQ(control.mode(), RunnerMode::kPdStand);
}

TEST(PpRunnerControl, PureServeRejectsReceiveAndPolicyActions) {
  PpRunnerControl control(RunnerMode::kPdStand, 123, "session", 16, true);
  SetRole(control, RunnerAction::kSetServer, LocalRole::kServer);
  std::uint64_t request_id = 2;
  for (auto action : {RunnerAction::kSetReceiver, RunnerAction::kEnterMotion,
                      RunnerAction::kEnterShadow}) {
    ASSERT_TRUE(control.Enqueue({request_id++, action, action != RunnerAction::kEnterShadow}));
    const auto decisions = control.ProcessPending(false, false);
    ASSERT_EQ(decisions.size(), 1U);
    EXPECT_EQ(decisions[0].reason, RunnerActionReason::kPureServeOnly);
    EXPECT_EQ(control.mode(), RunnerMode::kPdStand);
    EXPECT_EQ(control.local_role(), LocalRole::kServer);
  }
  for (auto mode : {RunnerMode::kMotion, RunnerMode::kShadow,
                    RunnerMode::kReferencePlayback}) {
    control.SetRuntimeMode(mode);
    EXPECT_EQ(control.mode(), RunnerMode::kPdStand);
  }
}

TEST(PpRunnerControl, PureServeCompletesInStandAndNormalServeStillEntersMotion) {
  for (bool pure : {false, true}) {
    PpRunnerControl control(RunnerMode::kPdStand, 123, "session", 16, pure);
    control.SetRuntimeMode(RunnerMode::kServe);
    control.CompleteServe();
    EXPECT_EQ(control.mode(), pure ? RunnerMode::kPdStand : RunnerMode::kMotion);
    control.SetRuntimeMode(RunnerMode::kPassive);
    EXPECT_EQ(control.mode(), RunnerMode::kPassive);
  }
}

TEST(PpRunnerControl, EncodesFrozenSchema2StateIncludingGripperCleanup) {
  PpRunnerControl control(RunnerMode::kPdStand, 1234,
                          "model21800_20260811T010203Z");
  control.ObserveExternalState(true, true, false, true, 5, 4, true);
  const auto state = control.EncodeState();

  ASSERT_EQ(state.size(), a3_pingpong::kRunnerStateSize);
  EXPECT_EQ(state[0], 2.0);
  EXPECT_EQ(state[1], 1234.0);
  EXPECT_EQ(state[3], 1.0);
  EXPECT_EQ(state[4], 1.0);
  EXPECT_EQ(state[5], 1.0);
  EXPECT_EQ(state[7], 0.0);
  EXPECT_EQ(state[12], 1.0);
  EXPECT_EQ(state[13], 5.0);
  EXPECT_EQ(state[14], 4.0);
  EXPECT_EQ(state[15], 1.0);
  EXPECT_GT(state[20], 0.0);
}

TEST(PpRunnerControl, RoleChangeIsStoppedOnlyAndIgnoresGripperTelemetry) {
  PpRunnerControl control(RunnerMode::kPdStand, 1, "session");
  SetRole(control, RunnerAction::kSetServer, LocalRole::kServer);
  EXPECT_EQ(control.role_epoch(), 1U);

  ASSERT_TRUE(control.Enqueue({2, RunnerAction::kSetServer, true}));
  auto decisions = control.ProcessPending(false, false);
  ASSERT_EQ(decisions.size(), 1U);
  EXPECT_EQ(decisions.front().result, RunnerActionResult::kAlreadySet);
  EXPECT_EQ(control.role_epoch(), 1U);

  ASSERT_TRUE(control.Enqueue({3, RunnerAction::kSetReceiver, true}));
  decisions =
      control.ProcessPending(false, false, true, 15, true, 4, true);
  ASSERT_EQ(decisions.size(), 1U);
  EXPECT_EQ(decisions.front().result, RunnerActionResult::kApplied);
  EXPECT_EQ(control.local_role(), LocalRole::kReceiver);

  control.SetRuntimeMode(RunnerMode::kMotion);
  ASSERT_TRUE(control.Enqueue({4, RunnerAction::kSetReceiver, true}));
  decisions = control.ProcessPending(false, false);
  EXPECT_EQ(decisions.front().result,
            RunnerActionResult::kRejectedWrongMode);
}

TEST(PpRunnerControl, ReceiverAloneMayUseExternalEnterMotion) {
  PpRunnerControl server(RunnerMode::kPdStand, 1, "server");
  SetRole(server, RunnerAction::kSetServer, LocalRole::kServer);
  ASSERT_TRUE(server.Enqueue({2, RunnerAction::kEnterMotion, true}));
  auto decisions = server.ProcessPending(false, false);
  ASSERT_EQ(decisions.size(), 1U);
  EXPECT_EQ(decisions.front().result,
            RunnerActionResult::kRejectedWrongRole);
  EXPECT_EQ(decisions.front().reason,
            RunnerActionReason::kReceiverRoleRequired);
  EXPECT_EQ(server.mode(), RunnerMode::kPdStand);

  PpRunnerControl receiver(RunnerMode::kPdStand, 1, "receiver");
  SetRole(receiver, RunnerAction::kSetReceiver, LocalRole::kReceiver);
  ASSERT_TRUE(receiver.Enqueue({2, RunnerAction::kEnterMotion, true}));
  decisions = receiver.ProcessPending(false, false);
  ASSERT_EQ(decisions.size(), 1U);
  EXPECT_EQ(decisions.front().result, RunnerActionResult::kApplied);
  EXPECT_EQ(receiver.mode(), RunnerMode::kMotion);
}

TEST(PpRunnerControl, ServerRepeatsServeFromReadyWithoutIntermediateStand) {
  PpRunnerControl control(RunnerMode::kPdStand, 1, "loop");
  SetRole(control, RunnerAction::kSetServer, LocalRole::kServer);
  for (int cycle = 0; cycle < 5; ++cycle) {
    control.EnqueueLocalAction(RunnerAction::kPrepareServe);
    const auto decisions = control.ProcessPending(false, false, true, cycle == 0 ? 0 : 12);
    ASSERT_EQ(decisions.size(), 1U);
    ASSERT_EQ(decisions[0].result, RunnerActionResult::kApplied);
    ASSERT_EQ(control.mode(), RunnerMode::kServe);
    // Start is ready for the command thread as soon as SERVE is visible,
    // before an action worker could call any controller method.
    EXPECT_TRUE(control.ConsumeServePrepare());
    EXPECT_FALSE(control.ConsumeServePrepare());
    control.CompleteServe();
    EXPECT_EQ(control.mode(), RunnerMode::kMotion);
  }
}

TEST(PpRunnerControl, PrepareServeStillRejectsTeleopPassiveAndReceiver) {
  PpRunnerControl control(RunnerMode::kPdStand, 1, "loop");
  SetRole(control, RunnerAction::kSetServer, LocalRole::kServer);
  for (auto mode : {RunnerMode::kTeleop, RunnerMode::kPassive, RunnerMode::kShadow}) {
    control.SetRuntimeMode(mode);
    control.EnqueueLocalAction(RunnerAction::kPrepareServe);
    EXPECT_EQ(control.ProcessPending(false, false, true, 12)[0].result,
              RunnerActionResult::kRejectedWrongMode);
    EXPECT_FALSE(control.ConsumeServePrepare());
  }
  control.SetRuntimeMode(RunnerMode::kMotion);
  control.EnqueueLocalAction(RunnerAction::kPrepareServe);
  EXPECT_EQ(control.ProcessPending(false, true, true, 5)[0].result,
            RunnerActionResult::kRejectedServeActive);
  EXPECT_FALSE(control.ConsumeServePrepare());
  PpRunnerControl receiver(RunnerMode::kPdStand, 2, "receiver");
  SetRole(receiver, RunnerAction::kSetReceiver, LocalRole::kReceiver);
  receiver.SetRuntimeMode(RunnerMode::kMotion);
  receiver.EnqueueLocalAction(RunnerAction::kPrepareServe);
  EXPECT_EQ(receiver.ProcessPending(false, false, true, 12)[0].result,
            RunnerActionResult::kRejectedWrongRole);
}

TEST(PpRunnerControl, ServerServeActionsFollowExactPhases) {
  PpRunnerControl control(RunnerMode::kPdStand, 1, "session");
  SetRole(control, RunnerAction::kSetServer, LocalRole::kServer);

  ASSERT_TRUE(control.EnqueueFlatRequest({2.0, 10.0, 7.0, 0.0}));
  auto decisions =
      control.ProcessPending(false, false, true, 0, true, 0, false);
  ASSERT_EQ(decisions.size(), 1U);
  EXPECT_EQ(decisions.front().result, RunnerActionResult::kApplied);
  EXPECT_TRUE(decisions.front().request_prepare_serve);
  EXPECT_EQ(control.mode(), RunnerMode::kServe);

  ASSERT_TRUE(control.EnqueueFlatRequest({2.0, 11.0, 8.0, 0.0}));
  decisions =
      control.ProcessPending(false, true, true, 3, true, 2, false);
  ASSERT_EQ(decisions.size(), 1U);
  EXPECT_EQ(decisions.front().result,
            RunnerActionResult::kAcceptedPending);
  EXPECT_TRUE(decisions.front().request_confirm_ball_loaded);

  // The active two-step flow enters WAIT_READY directly after PREPARE_SERVE.
  ASSERT_TRUE(control.EnqueueFlatRequest({2.0, 12.0, 9.0, 0.0}));
  decisions =
      control.ProcessPending(false, true, true, 5, true, -1, true);
  ASSERT_EQ(decisions.size(), 1U);
  EXPECT_EQ(decisions.front().result,
            RunnerActionResult::kAcceptedPending);
  EXPECT_TRUE(decisions.front().request_ready_to_serve);

  ASSERT_TRUE(control.EnqueueFlatRequest({2.0, 13.0, 12.0, 0.0}));
  decisions =
      control.ProcessPending(false, true, true, 5, true, -1, true);
  ASSERT_EQ(decisions.size(), 1U);
  EXPECT_EQ(decisions.front().result,
            RunnerActionResult::kAcceptedPending);
  EXPECT_TRUE(decisions.front().request_confirm_grip_secure);

  ASSERT_TRUE(control.EnqueueFlatRequest({2.0, 14.0, 9.0, 0.0}));
  decisions =
      control.ProcessPending(false, true, true, 5, true, 4, true);
  ASSERT_EQ(decisions.size(), 1U);
  EXPECT_EQ(decisions.front().result,
            RunnerActionResult::kAcceptedPending);
  EXPECT_TRUE(decisions.front().request_ready_to_serve);

  ASSERT_TRUE(control.Enqueue({15, RunnerAction::kConfirmBallLoaded, true}));
  decisions =
      control.ProcessPending(false, true, true, 5, true, 4, true);
  EXPECT_EQ(decisions.front().result, RunnerActionResult::kAlreadySet);
  EXPECT_EQ(decisions.front().reason,
            RunnerActionReason::kBallLoadMergedIntoPrepare);
  EXPECT_FALSE(decisions.front().request_confirm_ball_loaded);
}

TEST(PpRunnerControl, GripperCommandsIgnoreReceiptAndCleanupTelemetry) {
  PpRunnerControl control(RunnerMode::kPdStand, 1, "session");
  SetRole(control, RunnerAction::kSetServer, LocalRole::kServer);

  control.SetRuntimeMode(RunnerMode::kServe);
  ASSERT_TRUE(control.Enqueue(
      {10, RunnerAction::kConfirmLoadingZoneClear, true}));
  auto decisions =
      control.ProcessPending(false, true, true, 13, true, 2, false);
  ASSERT_EQ(decisions.size(), 1U);
  EXPECT_EQ(decisions.front().result, RunnerActionResult::kAlreadySet);
  EXPECT_EQ(decisions.front().reason,
            RunnerActionReason::kLoadingZoneClearRemoved);

  control.SetRuntimeMode(RunnerMode::kPdStand);
  ASSERT_TRUE(control.Enqueue({11, RunnerAction::kOpenGripper, true}));
  decisions =
      control.ProcessPending(false, false, true, 15, true, 4, true);
  ASSERT_EQ(decisions.size(), 1U);
  EXPECT_TRUE(decisions.front().request_open_gripper);

  ASSERT_TRUE(control.Enqueue({12, RunnerAction::kOpenGripper, true}));
  decisions =
      control.ProcessPending(false, false, true, 15, true, 2, true);
  EXPECT_EQ(decisions.front().result,
            RunnerActionResult::kAcceptedPending);
  EXPECT_TRUE(decisions.front().request_open_gripper);
}

TEST(PpRunnerControl, StandAbortsServeButEmergencyPassivePreemptsQueue) {
  PpRunnerControl serving(RunnerMode::kServe, 1, "serve");
  ASSERT_TRUE(serving.Enqueue(
      {20, RunnerAction::kEnterPdStand, true}));
  auto decisions =
      serving.ProcessPending(false, true, true, 3, true, 2, false);
  ASSERT_EQ(decisions.size(), 1U);
  EXPECT_TRUE(decisions.front().request_serve_abort);
  EXPECT_EQ(serving.mode(), RunnerMode::kServe);

  PpRunnerControl control(RunnerMode::kMotion, 1, "queue", 2);
  ASSERT_TRUE(control.Enqueue({21, RunnerAction::kSetServer, true}));
  ASSERT_TRUE(control.Enqueue({22, RunnerAction::kEmergencyPassive, true}));
  decisions = control.ProcessPending(false, false);
  ASSERT_EQ(decisions.size(), 2U);
  EXPECT_EQ(decisions[0].request.action,
            RunnerAction::kEmergencyPassive);
  EXPECT_EQ(control.mode(), RunnerMode::kPassive);
  EXPECT_EQ(decisions[1].request.action, RunnerAction::kSetServer);
  EXPECT_EQ(control.local_role(), LocalRole::kServer);
}

TEST(PpRunnerControl, FlatWireRejectsShadowWrongSchemaAndFractions) {
  PpRunnerControl control(RunnerMode::kPassive, 1, "session");
  EXPECT_FALSE(control.EnqueueFlatRequest({2.0, 50.0, 6.0, 0.0}));
  EXPECT_FALSE(control.EnqueueFlatRequest({1.0, 50.0, 1.0, 0.0}));
  EXPECT_FALSE(control.EnqueueFlatRequest({2.0, 50.5, 1.0, 0.0}));
  EXPECT_TRUE(control.ProcessPending(false, false).empty());
  const auto state = control.EncodeState();
  EXPECT_EQ(state[18], static_cast<double>(
                           static_cast<int>(
                               RunnerActionResult::kInvalidRequest)));
  EXPECT_EQ(state[19], static_cast<double>(
                           static_cast<int>(
                               RunnerActionReason::kMalformedRequest)));
}

TEST(PpRunnerControl, SessionFingerprintMatchesPythonFixture) {
  const auto fingerprint = a3_pingpong::RunnerSessionFingerprint(
      "model21800_20260811T010203Z");
  EXPECT_EQ(fingerprint, 47246369472706ULL);
  EXPECT_LT(fingerprint, a3_pingpong::kRunnerMaxExactFloatInteger);
}

}  // namespace

TEST(PpRunnerControl, KernelServeCompletesInStandAndKeepsServerRole) {
  PpRunnerControl control(RunnerMode::kPdStand, 1, "kernel");
  SetRole(control, RunnerAction::kSetServer, LocalRole::kServer);
  control.SetRuntimeMode(RunnerMode::kServe);
  control.CompleteServe(true);
  EXPECT_EQ(control.mode(), RunnerMode::kPdStand);
  EXPECT_EQ(control.local_role(), LocalRole::kServer);
  control.EnqueueLocalAction(RunnerAction::kPrepareServe);
  ASSERT_EQ(control.ProcessPending(false, false, true, 12)[0].result,
            RunnerActionResult::kApplied);
  EXPECT_EQ(control.mode(), RunnerMode::kServe);
}

TEST(PpRunnerControl, NormalAndPureServeKeepExistingCompletionModes) {
  for (bool pure : {false, true}) {
    PpRunnerControl control(RunnerMode::kServe, 1, "normal", 16, pure);
    control.CompleteServe(false);
    EXPECT_EQ(control.mode(), pure ? RunnerMode::kPdStand : RunnerMode::kMotion);
  }
}

namespace {

// ProcessPending(fault, serve_active, serve_capability, serve_state,
//                gain_nominal, gripper, cleanup, teleop_capable, input_ready,
//                dock_capable, dock_pose_ready, dock_start_near)
std::vector<a3_pingpong::RunnerActionDecision> Walk(PpRunnerControl& control,
                                                     RunnerAction action,
                                                     bool capable = true,
                                                     bool fault = false,
                                                     bool input_ready = false) {
  control.EnqueueLocalAction(action);
  return control.ProcessPending(fault, false, true, 0, true, -1, false, capable, input_ready,
                                true, true, true);
}

std::vector<a3_pingpong::RunnerActionDecision> Dock(PpRunnerControl& control, bool capable = true,
                                                     bool pose = true, bool near = true) {
  control.EnqueueLocalAction(RunnerAction::kEnterDock);
  return control.ProcessPending(false, false, true, 0, true, -1, false, true, false,
                                capable, pose, near);
}

TEST(PpRunnerWalkStand, StandIsTheHumanLikeStandFromEveryIdleMode) {
  PpRunnerControl control(RunnerMode::kPassive, 42, "walk");
  EXPECT_EQ(Walk(control, RunnerAction::kEnterWalkStand)[0].reason,
            RunnerActionReason::kPdStandRequired);
  // PASSIVE -> Stand goes straight to HumanLike.
  const auto stand = Walk(control, RunnerAction::kEnterPdStand);
  EXPECT_EQ(stand[0].result, RunnerActionResult::kApplied);
  EXPECT_TRUE(stand[0].hold_reference);
  EXPECT_EQ(control.mode(), RunnerMode::kWalkStand);
  EXPECT_EQ(Walk(control, RunnerAction::kEnterPdStand)[0].result, RunnerActionResult::kAlreadySet);
  for (auto mode : {RunnerMode::kPdStand, RunnerMode::kShadow, RunnerMode::kReferencePlayback}) {
    control.SetRuntimeMode(mode);
    EXPECT_EQ(Walk(control, RunnerAction::kEnterPdStand)[0].result, RunnerActionResult::kApplied);
    EXPECT_EQ(control.mode(), RunnerMode::kWalkStand);
  }
  // Receive policy -> Stand goes straight to HumanLike as well.
  control.SetRuntimeMode(RunnerMode::kMotion);
  const auto from_motion = Walk(control, RunnerAction::kEnterPdStand);
  EXPECT_EQ(from_motion[0].result, RunnerActionResult::kApplied);
  EXPECT_TRUE(from_motion[0].hold_reference);
  EXPECT_EQ(control.mode(), RunnerMode::kWalkStand);
  // Without HumanLike, or with a latched command fault, Stand is the old PD stand.
  PpRunnerControl legacy(RunnerMode::kPassive, 43, "walk");
  EXPECT_EQ(Walk(legacy, RunnerAction::kEnterPdStand, false)[0].result, RunnerActionResult::kApplied);
  EXPECT_EQ(legacy.mode(), RunnerMode::kPdStand);
  PpRunnerControl faulted(RunnerMode::kPassive, 44, "walk");
  Walk(faulted, RunnerAction::kEnterPdStand, true, true);
  EXPECT_EQ(faulted.mode(), RunnerMode::kPdStand);
  // The explicit walk-stand action still works from the stiff stand.
  control.SetRuntimeMode(RunnerMode::kPdStand);
  EXPECT_EQ(Walk(control, RunnerAction::kEnterWalkStand)[0].result, RunnerActionResult::kApplied);
  EXPECT_EQ(Walk(control, RunnerAction::kEmergencyPassive)[0].result, RunnerActionResult::kApplied);
  EXPECT_EQ(control.mode(), RunnerMode::kPassive);
}

TEST(PpRunnerWalkStand, ReadyAndServeFromWalkStandAreStagedThroughPdStand) {
  PpRunnerControl receiver(RunnerMode::kWalkStand, 42, "walk");
  // Roles can change in WALK_STAND.
  SetRole(receiver, RunnerAction::kSetReceiver, LocalRole::kReceiver);
  const auto ready = Walk(receiver, RunnerAction::kEnterMotion);
  EXPECT_EQ(ready[0].result, RunnerActionResult::kAcceptedPending);
  EXPECT_EQ(ready[0].reason, RunnerActionReason::kModeChanged);
  EXPECT_EQ(receiver.mode(), RunnerMode::kWalkStand);
  EXPECT_TRUE(receiver.TeleopStopRequested());
  EXPECT_TRUE(receiver.StandHandoffPending());
  // One staged action at a time; no role change while it settles.
  EXPECT_EQ(Walk(receiver, RunnerAction::kEnterMotion)[0].reason,
            RunnerActionReason::kPdStandRequired);
  EXPECT_EQ(Walk(receiver, RunnerAction::kSetServer)[0].result, RunnerActionResult::kRejectedWrongMode);
  EXPECT_EQ(Dock(receiver)[0].result, RunnerActionResult::kRejectedWrongMode);
  // Command thread: HumanLike quiet -> PD_STAND keeps the staged action ...
  receiver.SetRuntimeMode(RunnerMode::kPdStand);
  EXPECT_TRUE(receiver.StandHandoffPending());
  // ... and re-enqueues it once the stand blend settles.
  const auto staged = receiver.TakeStandHandoff();
  EXPECT_EQ(staged, RunnerAction::kEnterMotion);
  EXPECT_FALSE(receiver.StandHandoffPending());
  EXPECT_EQ(Walk(receiver, staged)[0].result, RunnerActionResult::kApplied);
  EXPECT_EQ(receiver.mode(), RunnerMode::kMotion);

  PpRunnerControl server(RunnerMode::kWalkStand, 43, "walk");
  SetRole(server, RunnerAction::kSetServer, LocalRole::kServer);
  const auto prepare = Walk(server, RunnerAction::kPrepareServe);
  EXPECT_EQ(prepare[0].result, RunnerActionResult::kAcceptedPending);
  EXPECT_EQ(prepare[0].reason, RunnerActionReason::kServePrepareRequested);
  EXPECT_FALSE(server.ConsumeServePrepare());
  // Stand cancels the staged serve and keeps WALK_STAND.
  EXPECT_EQ(Walk(server, RunnerAction::kEnterPdStand)[0].result, RunnerActionResult::kAlreadySet);
  EXPECT_FALSE(server.StandHandoffPending());
  EXPECT_FALSE(server.TeleopStopRequested());
  EXPECT_EQ(server.mode(), RunnerMode::kWalkStand);
  // PASSIVE also clears a staged action.
  Walk(server, RunnerAction::kPrepareServe);
  Walk(server, RunnerAction::kEmergencyPassive);
  EXPECT_FALSE(server.StandHandoffPending());
}

TEST(PpRunnerWalkStand, TeleopAndShadowFromWalkStand) {
  PpRunnerControl control(RunnerMode::kWalkStand, 42, "walk");
  EXPECT_EQ(Walk(control, RunnerAction::kEnterShadow)[0].result, RunnerActionResult::kRejectedWrongMode);
  EXPECT_EQ(Walk(control, RunnerAction::kEnterTeleop)[0].reason, RunnerActionReason::kTeleopInputNotReady);
  EXPECT_EQ(Walk(control, RunnerAction::kEnterTeleop, true, false, true)[0].result,
            RunnerActionResult::kApplied);
  EXPECT_EQ(control.mode(), RunnerMode::kTeleop);
  // Stand in TELEOP settles the feet; the command thread then lands in WALK_STAND.
  const auto stand = Walk(control, RunnerAction::kEnterPdStand);
  EXPECT_EQ(stand[0].reason, RunnerActionReason::kTeleopStopRequested);
  EXPECT_FALSE(control.StandHandoffPending());
  control.SetRuntimeMode(RunnerMode::kWalkStand);
  EXPECT_FALSE(control.TeleopStopRequested());
}

TEST(PpRunnerWalkStand, RemoteWireAcceptsWalkStandAndDock) {
  PpRunnerControl control(RunnerMode::kPdStand, 42, "walk");
  EXPECT_TRUE(control.EnqueueFlatRequest({2, 7, 15, 0}));
  EXPECT_EQ(control.ProcessPending(false, false, true, 0, true, -1, false, true, false)[0].result,
            RunnerActionResult::kApplied);
  EXPECT_EQ(control.mode(), RunnerMode::kWalkStand);
  EXPECT_TRUE(control.EnqueueFlatRequest({2, 8, 14, 0}));
  EXPECT_EQ(control.ProcessPending(false, false, true, 0, true, -1, false, true, false,
                                   true, true, true)[0].result,
            RunnerActionResult::kApplied);
  EXPECT_EQ(control.mode(), RunnerMode::kDock);
  EXPECT_TRUE(control.EnqueueFlatRequest({2, 9, 16, 0}));
  EXPECT_EQ(control.ProcessPending(false, false, true, 0, true, -1, false, true, false)[0].result,
            RunnerActionResult::kAcceptedPending);
  EXPECT_TRUE(control.FinishStandSettle(RunnerMode::kDock));
  EXPECT_EQ(control.mode(), RunnerMode::kPdStand);
  EXPECT_FALSE(control.FinishStandSettle(RunnerMode::kPdStand));
  EXPECT_EQ(Walk(control, RunnerAction::kEnterPdStand)[0].result, RunnerActionResult::kApplied);
  EXPECT_EQ(control.mode(), RunnerMode::kWalkStand);
  EXPECT_FALSE(control.EnqueueFlatRequest({2, 10, 18, 0}));
  EXPECT_STREQ(a3_pingpong::RunnerModeName(RunnerMode::kDock), "DOCK");
  EXPECT_STREQ(a3_pingpong::RunnerModeName(RunnerMode::kWalkStand), "WALK_STAND");
  EXPECT_STREQ(a3_pingpong::RunnerActionName(RunnerAction::kEnterWalkStand), "ENTER_WALK_STAND");
}

TEST(PpRunnerDock, AdmissionFromStandWalkStandOrTeleop) {
  PpRunnerControl control(RunnerMode::kPassive, 42, "dock");
  EXPECT_EQ(Dock(control)[0].reason, RunnerActionReason::kPdStandRequired);
  control.SetRuntimeMode(RunnerMode::kPdStand);
  EXPECT_EQ(Dock(control, false)[0].reason, RunnerActionReason::kDockUnavailable);
  EXPECT_EQ(Dock(control, true, false)[0].reason, RunnerActionReason::kDockMocapUnavailable);
  EXPECT_EQ(Dock(control, true, true, false)[0].reason, RunnerActionReason::kDockStartTooFar);
  EXPECT_EQ(control.mode(), RunnerMode::kPdStand);
  EXPECT_EQ(Dock(control)[0].result, RunnerActionResult::kApplied);
  EXPECT_EQ(control.mode(), RunnerMode::kDock);
  EXPECT_EQ(Dock(control)[0].result, RunnerActionResult::kAlreadySet);
  for (auto mode : {RunnerMode::kWalkStand, RunnerMode::kTeleop}) {
    control.SetRuntimeMode(mode);
    EXPECT_EQ(Dock(control)[0].result, RunnerActionResult::kApplied);
    EXPECT_EQ(control.mode(), RunnerMode::kDock);
  }
  for (auto mode : {RunnerMode::kMotion, RunnerMode::kServe, RunnerMode::kPassive}) {
    PpRunnerControl idle(mode, 42, "dock-admission");
    EXPECT_EQ(Dock(idle)[0].reason, RunnerActionReason::kPdStandRequired);
  }
  // A Teleop that is already settling cannot start a walk.
  control.SetRuntimeMode(RunnerMode::kTeleop);
  Walk(control, RunnerAction::kEnterPdStand);
  EXPECT_EQ(Dock(control)[0].reason, RunnerActionReason::kPdStandRequired);
}

TEST(PpRunnerDock, StandAbortsIntoWalkStand) {
  PpRunnerControl control(RunnerMode::kPdStand, 42, "dock");
  ASSERT_EQ(Dock(control)[0].result, RunnerActionResult::kApplied);
  const auto stand = Walk(control, RunnerAction::kEnterPdStand);
  EXPECT_EQ(stand[0].result, RunnerActionResult::kAcceptedPending);
  EXPECT_EQ(stand[0].reason, RunnerActionReason::kDockStopRequested);
  EXPECT_TRUE(control.TeleopStopRequested());
  EXPECT_FALSE(control.StandHandoffPending());
  EXPECT_EQ(control.mode(), RunnerMode::kDock);
  // The command thread lands in WALK_STAND; Reposition can start again there.
  control.SetRuntimeMode(RunnerMode::kWalkStand);
  EXPECT_FALSE(control.TeleopStopRequested());
  EXPECT_EQ(Dock(control)[0].result, RunnerActionResult::kApplied);
  for (auto action : {RunnerAction::kEnterMotion, RunnerAction::kPrepareServe,
                      RunnerAction::kEnterTeleop, RunnerAction::kEnterShadow,
                      RunnerAction::kEnterWalkStand}) {
    EXPECT_NE(Walk(control, action)[0].result, RunnerActionResult::kApplied)
        << a3_pingpong::RunnerActionName(action);
    EXPECT_EQ(control.mode(), RunnerMode::kDock);
  }
  EXPECT_EQ(Walk(control, RunnerAction::kEmergencyPassive)[0].result, RunnerActionResult::kApplied);
  EXPECT_EQ(control.mode(), RunnerMode::kPassive);
}

}  // namespace


TEST(PpRunnerControl, RestoreArmsPersistsInGuidedModesAndEndsOnDeparture) {
  using namespace a3_pingpong;
  PpRunnerControl control(RunnerMode::kPassive, 22, "stand-arm-test");
  auto restore = [&](int id, bool fault=false) {
    EXPECT_TRUE(control.EnqueueFlatRequest({2., static_cast<double>(id), 17., 0.}));
    return control.ProcessPending(fault, false, false, 0, true, 0, false, true)[0].result;
  };
  EXPECT_EQ(restore(21), RunnerActionResult::kRejectedWrongMode);
  control.SetRuntimeMode(RunnerMode::kPdStand);
  EXPECT_EQ(restore(22, true), RunnerActionResult::kRejectedRunnerFault);
  EXPECT_EQ(restore(23), RunnerActionResult::kApplied);
  control.SetRuntimeMode(RunnerMode::kWalkStand);
  EXPECT_TRUE(control.AutomaticStandArms());
  EXPECT_EQ(restore(24), RunnerActionResult::kAlreadySet);
  int id = 25;
  for (auto mode : {RunnerMode::kTeleop, RunnerMode::kDock}) {
    control.SetRuntimeMode(mode);
    EXPECT_EQ(restore(id++), RunnerActionResult::kAlreadySet);
    control.SetRuntimeMode(RunnerMode::kPassive);
    EXPECT_FALSE(control.AutomaticStandArms());
    EXPECT_EQ(restore(id++), RunnerActionResult::kRejectedWrongMode);
    control.SetRuntimeMode(mode);
    EXPECT_EQ(restore(id++), RunnerActionResult::kApplied);
    EXPECT_EQ(control.mode(), mode);
  }
}

TEST(PpRunnerDock, ReceiveRequiresBothStancesAndPreservesEmergencyStop) {
  PpRunnerControl control(RunnerMode::kWalkStand, 42, "dock-receive");
  SetRole(control, RunnerAction::kSetReceiver, LocalRole::kReceiver);
  ASSERT_EQ(Dock(control)[0].result, RunnerActionResult::kApplied);
  ASSERT_TRUE(control.FinishStandSettle(RunnerMode::kDock, true));
  ASSERT_EQ(Walk(control, RunnerAction::kEnterMotion)[0].result, RunnerActionResult::kAcceptedPending);
  ASSERT_TRUE(control.FinishStandSettle(RunnerMode::kWalkStand));
  EXPECT_EQ(control.TakeStandHandoff(), RunnerAction::kNone);
  EXPECT_FALSE(control.SetRuntimeMode(RunnerMode::kMotion));
  EXPECT_FALSE(control.ResolveDockReady(false));
  EXPECT_EQ(control.mode(), RunnerMode::kPdStand);
  ASSERT_EQ(Walk(control, RunnerAction::kEnterMotion)[0].result, RunnerActionResult::kAcceptedPending);
  ASSERT_TRUE(control.ResolveDockReady(true));
  EXPECT_TRUE(control.DockReceiveRequired());
  ASSERT_TRUE(control.FinishDockReceive(false));
  EXPECT_EQ(control.mode(), RunnerMode::kPdStand);
  ASSERT_EQ(Walk(control, RunnerAction::kEnterMotion)[0].result, RunnerActionResult::kAcceptedPending);
  ASSERT_TRUE(control.ResolveDockReady(true));
  ASSERT_TRUE(control.FinishDockReceive(true));
  EXPECT_FALSE(control.DockReceiveRequired());
  EXPECT_EQ(control.mode(), RunnerMode::kMotion);
  control.SetRuntimeMode(RunnerMode::kDock);
  control.SetRuntimeMode(RunnerMode::kPdStand);
  ASSERT_EQ(Walk(control, RunnerAction::kEnterMotion)[0].result, RunnerActionResult::kAcceptedPending);
  Walk(control, RunnerAction::kEmergencyPassive);
  EXPECT_FALSE(control.ResolveDockReady(true));
  EXPECT_FALSE(control.FinishDockReceive(false));
  EXPECT_EQ(control.mode(), RunnerMode::kPassive);
}
