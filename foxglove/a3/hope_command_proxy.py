#!/usr/bin/env python3
"""Explicit Foxglove actions for the local model_21800 Runner and Planner.

Every service maps to one frozen action.  The node accepts no shell, argv,
path, PID, signal, arbitrary mode, topic payload, or parameter from clients.
"""

from __future__ import annotations

from pathlib import Path
import threading
import json
import time

from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float64MultiArray, String
from std_srvs.srv import Trigger
from hope_monitor_core import read_ipv4_interface_signature
from hope_operations_core import BoundedWorker, OperationsState, RosComponent, telemetry_callback
from hope_operations_runtime import run_node

from hope_command_core import (
    calibration_receipt_id,
    parse_calibration_receipt_sha,
    publish_x_hit_request,
    wait_for_x_hit_status,
)
from hope_observer_core import (
    DecodeError,
    parse_planner_attempt,
    parse_positive_pid,
    parse_session_id,
    process_cmdline_matches,
)
from hope_runner_control_core import (
    MAX_EXACT_FLOAT_INTEGER,
    action_succeeded,
    encode_runner_request,
    runner_session_fingerprint,
)


class CommandProxyModule(RosComponent):
    def _poll_dds_interfaces(self):
        if getattr(self, "_shared_state", None) is not None and self._shared_state.admission.closed:
            return
        current = read_ipv4_interface_signature()
        if current is None:
            return
        if self._dds_interfaces is None:
            self._dds_interfaces = current
        elif current != self._dds_interfaces and not self._action_lock.locked():
            # Restart only this RPC proxy, after any in-flight action finishes.
            # Existing Runner ownership and modes are unaffected.
            raise RuntimeError("Network interfaces changed; reconnecting command proxy DDS")

    def __init__(self, node, *, shared_state=None, watch_interfaces=True) -> None:
        RosComponent.__init__(self, node)
        self._shared_state = shared_state or OperationsState()
        self._command_workers = BoundedWorker("hope-command", admission=self._shared_state.admission)
        self._urgent_workers = BoundedWorker("hope-emergency", admission=self._shared_state.admission)
        self._closed = False
        if watch_interfaces:
            self._dds_interfaces = read_ipv4_interface_signature()
            self.create_timer(1.0, self._poll_dds_interfaces)
        self._declare_parameter(
            "session_id_path", "/tmp/hope_model21800_session_id"
        )
        self._declare_parameter("runtime_root", "/tmp/hope_real")
        self._declare_parameter("planner_process_fragment", "hope_planner_cpp_node")
        self._declare_parameter("x_hit_timeout_s", 5.0)
        self._declare_parameter("runner_action_timeout_s", 2.0)
        self._declare_parameter(
            "calibration_service_v2", "/a3/calibration/recompute_ucb_robot_v2"
        )
        self._declare_parameter(
            "calibration_service_v3", "/a3/calibration/recompute_ucb_robot_v3"
        )
        # Cross-host DDS discovery is fast on the original venue LAN but can
        # take several seconds after the Laptop bridge starts on the field
        # Wi-Fi. Keep one transport-independent contract for both venues. The
        # calibration server itself may spend up to 30 s waiting for all ten
        # physical markers, so the proxy must not cancel it at 25 s.
        self._declare_parameter("calibration_service_discovery_timeout_s", 20.0)
        self._declare_parameter("calibration_timeout_s", 45.0)
        self._declare_parameter("base_pose_timeout_s", 10.0)
        self._declare_parameter("runner_state_stale_after_s", 1.5)

        self._session_id_path = Path(
            str(self.get_parameter("session_id_path").value)
        )
        self._runtime_root = Path(str(self.get_parameter("runtime_root").value))
        self._planner_process_fragment = str(
            self.get_parameter("planner_process_fragment").value
        )
        self._x_hit_timeout_s = float(self.get_parameter("x_hit_timeout_s").value)
        self._runner_action_timeout_s = float(
            self.get_parameter("runner_action_timeout_s").value
        )
        self._calibration_timeout_s = float(
            self.get_parameter("calibration_timeout_s").value
        )
        self._calibration_service_discovery_timeout_s = float(
            self.get_parameter("calibration_service_discovery_timeout_s").value
        )
        self._base_pose_timeout_s = float(
            self.get_parameter("base_pose_timeout_s").value
        )
        self._runner_state_stale_after_s = float(
            self.get_parameter("runner_state_stale_after_s").value
        )
        if self._x_hit_timeout_s <= 0.0:
            raise ValueError("x_hit_timeout_s must be positive")
        if self._runner_action_timeout_s <= 0.0:
            raise ValueError("runner_action_timeout_s must be positive")
        if self._calibration_timeout_s <= 0.0:
            raise ValueError("calibration_timeout_s must be positive")
        if self._calibration_service_discovery_timeout_s <= 0.0:
            raise ValueError(
                "calibration_service_discovery_timeout_s must be positive"
            )
        if self._base_pose_timeout_s <= 0.0:
            raise ValueError("base_pose_timeout_s must be positive")
        if self._runner_state_stale_after_s <= 0.0:
            raise ValueError("runner_state_stale_after_s must be positive")

        self._action_lock = threading.Lock()
        self._runner_request_lock = threading.Lock()
        self._runner_state_condition = self._shared_state.runner.condition
        self._base_packet_condition = self._shared_state.base.condition
        self._runner_request_id = time.time_ns() & (MAX_EXACT_FLOAT_INTEGER - 1)
        if self._runner_request_id == 0:
            self._runner_request_id = 1
        self._callback_group = ReentrantCallbackGroup()
        self._calibration_clients = {
            profile: self.create_client(
                Trigger,
                str(self.get_parameter(parameter_name).value),
                callback_group=self._callback_group,
            )
            for profile, parameter_name in (
                ("V2", "calibration_service_v2"),
                ("V3", "calibration_service_v3"),
            )
        }
        receipt_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._calibration_success_publisher = self.create_publisher(
            Bool, "/hope/calibration/success", receipt_qos
        )
        self._calibration_status_publisher = self.create_publisher(
            String, "/hope/calibration/status", receipt_qos
        )
        self._calibration_profile_publisher = self.create_publisher(
            String, "/hope/calibration/profile", receipt_qos
        )
        self._publish_calibration_status(
            False, "WAITING FOR SAVED CALIBRATION AND LIVE BASE RECEIPT"
        )
        if shared_state is None:
            self.create_subscription(String, "/hope/field/status", self._field_status_callback,
                                     10, callback_group=self._callback_group)
        else:
            self.create_timer(0.5, self._poll_field_status)
        if getattr(self._node, "_native_operations_transport", False):
            self._node.configure_native_runner(self._runner_action_timeout_s, self._runner_request_id)
            self._runner_request_publisher = None
        else:
            self._runner_request_publisher = self.create_publisher(
                Float64MultiArray, "/hope/runner/control_request_hdu_flat", 10)
        if shared_state is None:
            self._runner_state_subscription = self.create_subscription(
                Float64MultiArray,
                "/hope/runner/state_hdu_flat",
                self._runner_state_callback,
                10,
                callback_group=self._callback_group,
            )
            self._base_pose_subscription = self.create_subscription(
                Float64MultiArray,
                "/a3/base_pose_flat",
                self._base_pose_callback,
                10,
                callback_group=self._callback_group,
            )
        self._calibration_services = {
            profile: self.create_service(
                Trigger,
                f"/hope/calibrate_{profile.lower()}",
                self._worker_callback(self._calibration_callback(profile), self._command_workers),
                callback_group=self._callback_group,
            )
            for profile in ("V2", "V3")
        }
        self._refresh_service = self.create_service(
            Trigger,
            "/hope/refresh_x_hit",
            self._worker_callback(self._refresh_x_hit, self._command_workers),
            callback_group=self._callback_group,
        )
        self._runner_services = {
            service_name: self.create_service(
                Trigger,
                f"/hope/runner/{service_name}",
                self._worker_callback(self._runner_action_callback(action_name),
                                      self._urgent_workers if action_name == "EMERGENCY_PASSIVE"
                                      else self._command_workers),
                callback_group=self._callback_group,
            )
            for service_name, action_name in (
                ("set_server", "SET_SERVER"),
                ("set_receiver", "SET_RECEIVER"),
                ("enter_pd_stand", "ENTER_PD_STAND"),
                ("enter_motion", "ENTER_MOTION"),
                ("enter_teleop", "ENTER_TELEOP"),
                ("enter_walk_stand", "ENTER_WALK_STAND"),
                ("enter_rigid_pd_stand", "ENTER_RIGID_PD_STAND"),
                ("restore_stand_arms", "RESTORE_STAND_ARMS"),
                ("enter_dock", "ENTER_DOCK"),
                ("emergency_passive", "EMERGENCY_PASSIVE"),
                ("prepare_serve", "PREPARE_SERVE"),
                ("confirm_ball_loaded", "CONFIRM_BALL_LOADED"),
                ("confirm_grip_secure", "CONFIRM_GRIP_SECURE"),
                ("ready_to_serve", "READY_TO_SERVE"),
                ("open_gripper", "OPEN_GRIPPER"),
            )
        }
        self.get_logger().info(
            f"Runner command proxy started: {len(self._runner_services)} fixed local-Runner actions plus "
            "separate V2/V3 world-to-pelvis calibration and Planner refresh_x_hit"
        )

    def _runner_state_callback(self, message: Float64MultiArray) -> None:
        self._shared_state.runner.update(message.data)

    @telemetry_callback
    def _poll_field_status(self):
        status = self._shared_state.field_status()
        if status is not None:
            self._apply_field_status(status.parsed)

    def _field_status_callback(self, message: String) -> None:
        # The standalone entry point still receives the external JSON wire.
        if self._action_lock.locked():
            return
        try:
            parsed = json.loads(message.data)
        except (ValueError, TypeError, AttributeError):
            self._publish_calibration_status(False, "INVALID SAVED CALIBRATION STATUS")
            return
        self._apply_field_status(parsed)

    def _apply_field_status(self, status) -> None:
        # The saved receipt survives Runner sessions. Success here means that
        # the current live base actually uses that saved receipt, not a new fit.
        # Retain every poll: unchanged metadata can acquire/lose a live receipt.
        if self._action_lock.locked():
            return
        try:
            metadata = status.get("calibration")
            if not metadata:
                self._publish_calibration_status(False, "NO SAVED CALIBRATION")
                return
            expected = calibration_receipt_id(metadata["sha256"])
            with self._base_packet_condition:
                snapshot = self._shared_state.base.snapshot()
                packet = snapshot.value
                valid = (packet is not None and packet.valid
                         and packet.calibration_id == expected
                         and time.monotonic() - snapshot.received_ns * 1e-9 <= 1.0)
            self._publish_calibration_status(
                valid, f"SAVED {metadata['name']} · " +
                ("LIVE RECEIPT VALID" if valid else "WAITING FOR MATCHING LIVE BASE"),
                metadata["profile"].upper())
        except (ValueError, KeyError, TypeError, AttributeError):
            self._publish_calibration_status(False, "INVALID SAVED CALIBRATION STATUS")

    def _base_pose_callback(self, message: Float64MultiArray) -> None:
        self._shared_state.base.update(message.data)

    def _next_runner_request_id(self) -> int:
        with self._runner_request_lock:
            self._runner_request_id += 1
            if self._runner_request_id > MAX_EXACT_FLOAT_INTEGER:
                self._runner_request_id = 1
            return self._runner_request_id

    def _runner_action_callback(self, action_name: str):
        def callback(
            _request: Trigger.Request, response: Trigger.Response
        ) -> Trigger.Response:
            return self._run_runner_action(
                action_name,
                response,
                urgent=action_name == "EMERGENCY_PASSIVE",
                native_epoch=getattr(_request, "_native_runner_epoch", None),
                native_received=getattr(_request, "_native_runner_received", None),
            )

        return callback

    def _run_runner_action(
        self,
        action_name: str,
        response: Trigger.Response,
        *,
        urgent: bool = False,
        native_epoch=None,
        native_received=None,
    ) -> Trigger.Response:
        lock_acquired = False
        if not urgent and not self._action_lock.acquire(blocking=False):
            response.success = False
            response.message = "another explicit operator action is already in progress"
            return response
        if not urgent:
            lock_acquired = True
        try:
            if getattr(getattr(self, "_node", None), "_native_operations_transport", False):
                # Preserve the audited ordinary action/calibration lock; native
                # code owns the fixed wire, IDs and ACK timing. Emergency is
                # served directly in C++ and does not depend on this IPC lane.
                result = self._node.native_runner_action(action_name, self._runner_action_timeout_s,
                                                        native_epoch, native_received)
                response.success, response.message = result["success"], result["message"]
                return response
            request_id = self._next_runner_request_id()
            message = Float64MultiArray()
            message.data = encode_runner_request(request_id, action_name)
            # ELink/clock/telemetry observations are diagnostic only. Preserve
            # the existing native state-machine and vendor safety decisions;
            # an unaudited observer must not become a new action prerequisite.
            self._runner_request_publisher.publish(message)

            deadline = time.monotonic() + self._runner_action_timeout_s
            with self._runner_state_condition:
                while True:
                    snapshot = self._shared_state.runner.snapshot()
                    state = snapshot.value
                    if state is not None and state.last_action_id == request_id:
                        response.success = action_succeeded(
                            state.last_action_result
                        )
                        response.message = (
                            f"request={request_id} action={state.last_action} "
                            f"result={state.last_action_result} "
                            f"reason={state.last_action_reason} "
                            f"boot={state.boot_id} seq={state.state_sequence} "
                            f"mode={state.run_mode} role={state.local_role}"
                        )
                        return response
                    remaining = deadline - time.monotonic()
                    if remaining <= 0.0:
                        response.success = False
                        response.message = (
                            f"request={request_id} action={action_name} not confirmed "
                            f"within {self._runner_action_timeout_s:.1f}s; "
                            f"{snapshot.error or 'latest Runner state did not acknowledge it'}"
                        )
                        return response
                    self._runner_state_condition.wait(timeout=remaining)
        except (DecodeError, ValueError) as exc:
            response.success = False
            response.message = f"Runner action was not published: {exc}"
            return response
        finally:
            if lock_acquired:
                self._action_lock.release()

    def _current_session_and_hdu_directory(self) -> tuple[str, Path]:
        session_id = self._current_session_id()
        hdu_dir = self._runtime_root / session_id / "hdu"
        attempt = parse_planner_attempt(
            (hdu_dir / "current_planner_attempt").read_text(encoding="utf-8")
        )
        pid = parse_positive_pid(
            (hdu_dir / attempt / "pid.txt").read_text(encoding="utf-8")
        )
        cmdline = (Path("/proc") / str(pid) / "cmdline").read_bytes()
        if not process_cmdline_matches(cmdline, self._planner_process_fragment):
            raise DecodeError(
                "recorded Planner PID is absent or does not match hope_planner_cpp_node"
            )
        return session_id, hdu_dir

    def _current_session_id(self) -> str:
        return parse_session_id(
            self._session_id_path.read_text(encoding="utf-8")
        )

    def _current_hdu_directory(self) -> Path:
        return self._current_session_and_hdu_directory()[1]

    def _runner_pd_stand_error(self, session_id: str) -> str:
        with self._runner_state_condition:
            snapshot = self._shared_state.runner.snapshot()
            state = snapshot.value
            received = snapshot.received_ns * 1e-9
            state_error = snapshot.error
        if (
            state is None
            or received <= 0.0
            or time.monotonic() - received > self._runner_state_stale_after_s
        ):
            return state_error or "Runner state is absent or stale"
        if state.session_fingerprint != runner_session_fingerprint(session_id):
            return "Runner state does not match the managed lifecycle session"
        if state.command_fault_latched:
            return "Runner command fault is latched"
        if state.run_mode != "PD_STAND":
            return f"Runner mode is {state.run_mode}; settled PD_STAND is required"
        return ""

    def _publish_calibration_status(
        self, success: bool, detail: str, profile: str = "NONE"
    ) -> None:
        self._calibration_success_publisher.publish(Bool(data=success))
        self._calibration_status_publisher.publish(String(data=detail))
        self._calibration_profile_publisher.publish(String(data=profile))

    def _calibration_callback(self, profile: str):
        def callback(
            request: Trigger.Request, response: Trigger.Response
        ) -> Trigger.Response:
            return self._calibrate(profile, request, response)

        return callback

    @staticmethod
    def _wait_for_future(future, timeout_s: float) -> bool:
        completed = threading.Event()
        future.add_done_callback(lambda _future: completed.set())
        return completed.wait(timeout=timeout_s)

    def _wait_for_calibrated_base(
        self, expected_calibration_id: int, not_before_monotonic: float
    ) -> None:
        deadline = time.monotonic() + self._base_pose_timeout_s
        with self._base_packet_condition:
            while True:
                snapshot = self._shared_state.base.snapshot()
                packet = snapshot.value
                received = snapshot.received_ns * 1e-9
                if (
                    packet is not None
                    and packet.valid
                    and packet.calibration_id == expected_calibration_id
                    and received >= not_before_monotonic
                    and time.monotonic() - received <= 1.0
                ):
                    return
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    raise TimeoutError(
                        "new calibration receipt was not observed in fresh "
                        f"/a3/base_pose_flat: {snapshot.error or 'receipt mismatch'}"
                    )
                self._base_packet_condition.wait(timeout=remaining)

    def _calibrate(
        self,
        profile: str,
        _request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        if not self._action_lock.acquire(blocking=False):
            response.success = False
            response.message = "another explicit operator action is already in progress"
            return response
        calibration_client = self._calibration_clients[profile]
        self._publish_calibration_status(
            False, f"CALI {profile} STARTING", profile
        )
        try:
            try:
                session_id = self._current_session_id()
                runner_error = self._runner_pd_stand_error(session_id)
                if runner_error:
                    raise DecodeError(runner_error)
                if not calibration_client.service_is_ready():
                    self._publish_calibration_status(
                        False,
                        f"CALI {profile} · WAITING FOR LAPTOP SERVICE DISCOVERY",
                        profile,
                    )
                    if not calibration_client.wait_for_service(
                        timeout_sec=self._calibration_service_discovery_timeout_s
                    ):
                        raise DecodeError(
                            f"laptop CALI {profile} service was not discovered "
                            f"within "
                            f"{self._calibration_service_discovery_timeout_s:.1f}s"
                        )

                self._publish_calibration_status(
                    False,
                    f"CALI {profile} · CAPTURING 10 MARKERS · "
                    "deriving world→pelvis JSON snapshot",
                    profile,
                )
                future = calibration_client.call_async(Trigger.Request())
                if not self._wait_for_future(future, self._calibration_timeout_s):
                    future.cancel()
                    raise TimeoutError("10-marker calibration service timed out")
                try:
                    calibration_response = future.result()
                except Exception as exc:  # noqa: BLE001 - surface ROS call failure
                    raise DecodeError(
                        f"10-marker calibration service call failed: {exc}"
                    ) from exc
                if calibration_response is None:
                    raise DecodeError("10-marker calibration returned no response")
                if not calibration_response.success:
                    raise DecodeError(
                        calibration_response.message or "10-marker calibration failed"
                    )
                receipt_sha = parse_calibration_receipt_sha(
                    calibration_response.message
                )
                receipt_id = calibration_receipt_id(receipt_sha)
                calibration_completed = time.monotonic()

                self._publish_calibration_status(
                    False,
                    f"CALI {profile} · WAITING FOR FRESH "
                    "world→pelvis_link RECEIPT",
                    profile,
                )
                self._wait_for_calibrated_base(receipt_id, calibration_completed)
                runner_error = self._runner_pd_stand_error(session_id)
                if runner_error:
                    raise DecodeError(
                        f"Runner left safe calibration state: {runner_error}"
                    )

                self._publish_calibration_status(
                    False,
                    f"CALI {profile} · WORLD→PELVIS READY · "
                    "JSON receipt persisted; x_hit unchanged",
                    profile,
                )
            except (OSError, DecodeError, TimeoutError, ValueError) as exc:
                detail = str(exc)
                self._publish_calibration_status(
                    False, f"CALI {profile} FAILED · {detail}", profile
                )
                response.success = False
                response.message = f"calibration not confirmed: {detail}"
                return response

            detail = (
                f"profile={profile} calibration_sha={receipt_sha} "
                f"base_calibration_id={receipt_id} "
                "world_to_pelvis_snapshot=persisted x_hit=unchanged"
            )
            self._publish_calibration_status(
                True, f"CALI {profile} COMPLETE · {detail}", profile
            )
            response.success = True
            response.message = detail
            return response
        finally:
            self._action_lock.release()

    def _refresh_x_hit(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        if not self._action_lock.acquire(blocking=False):
            response.success = False
            response.message = "another explicit operator action is already in progress"
            return response
        try:
            try:
                hdu_dir = self._current_hdu_directory()
                request_id = str(time.time_ns())
                publish_x_hit_request(hdu_dir / "x_hit.request", request_id)
                status = wait_for_x_hit_status(
                    hdu_dir / "x_hit.status",
                    request_id,
                    timeout_s=self._x_hit_timeout_s,
                )
            except FileExistsError:
                response.success = False
                response.message = (
                    "x_hit.request already exists; it was not overwritten. "
                    "Inspect Planner and the existing request before retrying"
                )
                return response
            except (OSError, DecodeError, TimeoutError, ValueError) as exc:
                response.success = False
                response.message = f"refresh_x_hit not confirmed: {exc}"
                return response

            response.success = status.success
            response.message = (
                f"request={status.request_id} success={int(status.success)} "
                f"{status.message}"
            )
            return response
        finally:
            self._action_lock.release()

    def stop_accepting(self):
        self._shared_state.admission.seal()
        self._command_workers.stop_accepting()
        self._urgent_workers.stop_accepting()

    def close(self):
        if self._closed:
            return
        self._closed = True
        self.stop_accepting()
        self._command_workers.close()
        self._urgent_workers.close()

    def quiescent(self):
        return not (self._command_workers.busy or self._urgent_workers.busy
                    or self._action_lock.locked())


class HopeCommandProxy(Node, CommandProxyModule):
    """Compatibility entry point; composition injects its Node into the module."""
    def __init__(self):
        Node.__init__(self, "hope_command_proxy", start_parameter_services=False)
        CommandProxyModule.__init__(self, self)

    def destroy_node(self):
        try:
            self.close()
        finally:
            self._shared_state.admission.close()
            result = Node.destroy_node(self)
        return result


def main() -> None:
    run_node(HopeCommandProxy)


if __name__ == "__main__":
    main()
