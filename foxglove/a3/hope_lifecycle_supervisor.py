#!/usr/bin/env python3
"""HDU-resident fixed lifecycle orchestration for the Runner hardware runbook."""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
from contextlib import nullcontext
from datetime import datetime, timezone
from pathlib import Path
import os
import json
import re
import subprocess
import threading
import time
import uuid

import rclpy
from geometry_msgs.msg import PoseStamped
from rcl_interfaces.msg import ParameterType, SetParametersResult
from rcl_interfaces.srv import SetParameters
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from hope_operations_core import BoundedWorker, CachedCall, RosComponent, SharedWire, WorkerAdmission, telemetry_callback
from hope_operations_runtime import run_node
from hope_runner_control_core import decode_runner_state, runner_session_fingerprint
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, Float64MultiArray, String, UInt32
from std_srvs.srv import Trigger

from hope_config_runtime import owner_status, read_status, require_applied
from hope_connection_identity import validate_network_migration
from hope_field_operations import FieldOperations
from hope_distributed_recording import DistributedRecorder
from hope_elink_health import ElinkHealthLatch, ProbeError, run_passive_probe
from hope_elink_fault import PersistentElinkFault
from hope_elink_clock import ClockQualificationGuard
from hope_elink_telemetry import ElinkTelemetryTracker, load_telemetry_contract
from hope_elink_telemetry_ros import ElinkTelemetrySubscriptions
from hope_player_positions import PlayerPositions
from hope_log_collection import LogCollector
from hope_mocap_recovery import MocapRecoveryMixin
from hope_operations_recovery import SessionReceipt

from hope_lifecycle_core import (
    CONFIG_FIELDS,
    HelperEvent,
    LifecycleConfig,
    apply_config_updates,
    load_config,
    parse_helper_event,
    release_hardware_operation_lock,
    save_config_atomic,
    try_acquire_hardware_operation_lock,
    validate_session_id,
)


LIFECYCLE_HELPER = "/usr/local/libexec/hope-lifecycle"
# Trusted service configuration only; never accepted from a browser request.
LAPTOP_LIFECYCLE_HELPER = os.environ.get("HOPE_LAPTOP_LIFECYCLE_HELPER", LIFECYCLE_HELPER)
if re.fullmatch(r"/[A-Za-z0-9_./-]+", LAPTOP_LIFECYCLE_HELPER) is None:
    raise RuntimeError("HOPE_LAPTOP_LIFECYCLE_HELPER must be an absolute executable path")
MAC_LIFECYCLE_HELPER = os.environ.get(
    "HOPE_MAC_LIFECYCLE_HELPER", "/home/operator/.local/libexec/hope-lifecycle"
)
if (re.fullmatch(r"/[A-Za-z0-9_./-]+", MAC_LIFECYCLE_HELPER) is None
        or any(part in {"", ".", ".."} for part in MAC_LIFECYCLE_HELPER.split("/")[1:])):
    raise RuntimeError("HOPE_MAC_LIFECYCLE_HELPER must be a safe absolute executable path")
CONFIG_PATH = Path("/var/lib/hope-lifecycle/config.json")
LAPTOP_USER = os.environ.get("HOPE_LAPTOP_USER", "operator").strip()
MAC_USER = os.environ.get("HOPE_MAC_USER", "operator").strip()
ROBOT_USER = os.environ.get("HOPE_ROBOT_USER", "agi").strip()
for _name, _value in (
    ("HOPE_LAPTOP_USER", LAPTOP_USER),
    ("HOPE_MAC_USER", MAC_USER),
    ("HOPE_ROBOT_USER", ROBOT_USER),
):
    if re.fullmatch(r"[a-z_][a-z0-9_-]{0,31}", _value) is None:
        raise RuntimeError(f"{_name} is not a safe POSIX account name")
if MAC_USER == "root":
    raise RuntimeError("HOPE_MAC_USER must be a non-root container account")
SSH_OPTIONS = (
    "-T",
    "-o", "BatchMode=yes",
    "-o", "ConnectTimeout=3",
    "-o", "ConnectionAttempts=1",
    "-o", "ServerAliveInterval=2",
    "-o", "ServerAliveCountMax=2",
)
RUNNER_STATE_FRESHNESS_S = 1.5
RUNNER_START_VERIFY_TIMEOUT_S = 15.0


class LifecycleFailure(RuntimeError):
    pass


class RunModeNotSwitched(Exception):
    """The configuration is saved, but the run mode could not follow its mocap system."""


def _suspend_elink_telemetry(node):
    """Suspend diagnostic sampling before an intentional HAL transition."""
    tracker = getattr(node, "_elink_telemetry", None)
    if tracker is not None:
        tracker.unbind_generation()


def _retire_session_receipt(node):
    receipt = getattr(node, "_session_receipt", None)
    if receipt is not None:
        try:
            receipt.clear()
        except OSError as exc:
            node.get_logger().warning(f"Could not retire session receipt after confirmed cleanup: {exc}")


class LifecycleBackend:
    """Execute only checked-in helpers with a validated fixed argument layout."""

    def __init__(self, *, run=subprocess.run):
        self._run = run

    def observe_elink(self, config: LifecycleConfig):
        return run_passive_probe(
            self._ssh(f"{ROBOT_USER}@{config.mdu_internal_ip}", "python3", "-"),
            timeout_s=2.0, run=self._run)

    def audit_elink(self, config: LifecycleConfig) -> dict:
        """Read-only once per START; never hash binaries in a control callback."""
        result = self._run(self._ssh(
            f"{ROBOT_USER}@{config.mdu_internal_ip}",
            "/usr/local/libexec/hope_elink_scheduler.py", "check-hardware",
            "--lifecycle", LIFECYCLE_HELPER),
            capture_output=True, text=True, timeout=5, check=False)
        if result.returncode:
            raise ValueError("ELINK_TELEMETRY_HARDWARE_AUDIT_UNAVAILABLE")
        value = json.loads(result.stdout)
        if not isinstance(value, dict):
            raise ValueError("ELINK_TELEMETRY_HARDWARE_AUDIT_MALFORMED")
        return value

    @staticmethod
    def _ssh(host: str, *remote: str) -> list[str]:
        return ["/usr/bin/ssh", *SSH_OPTIONS, host, *remote]

    @staticmethod
    def _laptop(config: LifecycleConfig) -> tuple[str, str]:
        if config.operator_profile == "mac":
            # bind installs this stable alias for the loopback reverse tunnel.
            # The Wi-Fi IP is still used for DDS and session metadata, not identity.
            return f"{MAC_USER}@hope-mac-operator", MAC_LIFECYCLE_HELPER
        if config.operator_profile == "linux":
            return f"{LAPTOP_USER}@{config.laptop_wifi_ip}", LAPTOP_LIFECYCLE_HELPER
        raise ValueError("unknown operator_profile")

    def _invoke(
        self,
        argv: list[str],
        *,
        timeout_s: float,
        event_callback,
    ) -> str:
        completed = self._run(
            argv,
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            timeout=timeout_s,
            check=False,
        )
        last_event = None
        for raw_line in completed.stdout.splitlines():
            event = parse_helper_event(raw_line)
            if event is not None:
                last_event = event
                event_callback(event)
        if completed.returncode != 0:
            detail = completed.stderr.strip().splitlines()
            if last_event is not None and last_event.state == "FAILED":
                reason = last_event.reason
            else:
                reason = detail[-1] if detail else f"exit code {completed.returncode}"
            raise LifecycleFailure(f"helper failed: {reason[:240]}")
        return completed.stdout

    @staticmethod
    def _packetizer_profile_env() -> str:
        path = Path("/var/lib/hope-lifecycle/policy-models/selected.json")
        try:
            model = json.loads(path.read_text())["model"]
        except FileNotFoundError:
            model = None
        return "HOPE_PACKETIZER_PROFILE=" + (model if model in {"model23700", "model54000", "model137000", "model159000", "model163000", "model196000", "model199000", "model205000", "model209000", "model213000", "model221000"} else "default")

    def start(self, config: LifecycleConfig, session_id: str, event_callback,
              mode: str = "OPTITRACK", csv_sha: str = "DEFAULT", ball_model: str | None = None,
              before_mutation=None) -> None:
        validate_session_id(session_id)
        self.ball_model_verification = None
        laptop, laptop_helper = self._laptop(config)
        mdu = f"{ROBOT_USER}@{config.mdu_internal_ip}"
        motive_arg = config.motive_ip or "NONE"
        common = [
            session_id,
            config.laptop_wifi_ip,
            config.hdu_wifi_ip,
            config.mdu_internal_ip,
            motive_arg,
            config.table_side,
            mode,
            csv_sha,
            config.gripper_profile,
        ]
        commands = (
            ("PREFLIGHT", self._ssh(laptop, laptop_helper, "preflight-laptop", *common), 15.0),
            ("PREFLIGHT", [LIFECYCLE_HELPER, "preflight-hdu", *common], 15.0),
            ("PREFLIGHT", self._ssh(mdu, LIFECYCLE_HELPER, "preflight-mdu", *common), 15.0),
            # Explicit mutating boundary: vendor camera cleanup is NOT a
            # read-only preflight. Track it so failures retain cleanup context.
            ("BACKGROUND", [LIFECYCLE_HELPER, "prepare-background-hdu", *common], 180.0),
            ("SESSION", self._ssh(laptop, laptop_helper, "prepare-laptop", *common), 45.0),
            # The independently connected receiver may carry an old debug session.
            # Rebind it through the managed helper before HAL/Runner so role-2
            # echoes use this START's fingerprint; never learn it from DDS.
            ("MOCAP", self._ssh(laptop, "/usr/bin/env",
                                      self._packetizer_profile_env(), "HOPE_LIFECYCLE_MACHINE_ID=" + Path("/etc/machine-id").read_text().strip(),
                                      laptop_helper, "reconnect-laptop", *common,
                               config.mocap_source, config.vrpn_ip or "NONE",
                               config.vrpn_port, config.vrpn_units, config.pants_profile,
                               # stop (<=5 s) + retire the old receiver (13 s of stages + polling) + start
                               config.vrpn_world_frame_confirmed, config.world_frame), 40.0),
            ("SESSION", [LIFECYCLE_HELPER, "prepare-hdu", *common], 15.0),
            ("SESSION", self._ssh(mdu, LIFECYCLE_HELPER, "prepare-mdu", *common), 15.0),
            # The receiver above is bound to the same session as the Runner
            # heartbeat; live player visibility is not required for PASSIVE.
            # Keep placement telemetry independent of slow/failed Runner bring-up.
            ("BASE_RELAY", [LIFECYCLE_HELPER, "start-base", *common], 10.0),
            ("PLANNER", [LIFECYCLE_HELPER, "start-planner", *common], 20.0),
            # agibot_pm has a 90 s systemd stop timeout on the MDU. Field
            # shutdown commonly takes 40-60 s, so do not orphan a successful
            # remote HAL transition behind an undersized SSH timeout.
            ("HAL", self._ssh(mdu, LIFECYCLE_HELPER, "start-hal", *common), 120.0),
            ("RUNNER", self._ssh(mdu, LIFECYCLE_HELPER, "start-runner", *common), 60.0),
            # The MDU AimRT participant must exist before this explicit-peer
            # HDU participant.  Reversing these two steps reproduces the field
            # failure where Runner DATA reaches the HDU UDP socket but the old
            # reader callback never matches. Base has its own early participant
            # and remains available if this Runner gateway fails.
            (
                "TRANSPORT_GATEWAY",
                [LIFECYCLE_HELPER, "start-transport-gateway", *common],
                20.0,
            ),
        )
        if mode == "KERNEL":
            commands = tuple(item for item in commands
                             if not (item[1][0] == "/usr/bin/ssh" and laptop in item[1])
                             and item[0] not in {"BASE_RELAY", "PLANNER"})
        mutation_started = False
        for step, argv, timeout_s in commands:
            if step != "PREFLIGHT" and not mutation_started:
                if before_mutation is not None:
                    before_mutation()
                mutation_started = True
            event_callback(HelperEvent(step=step, state="STARTING", reason="REQUESTED"))
            self._invoke(
                list(argv), timeout_s=timeout_s, event_callback=event_callback
            )
            if step == "PLANNER":
                planner = self.exchange_assets("hdu", config, {"op": "verify_ball_model", "model": ball_model,
                                                               "require_running": True})
                packetizer = self.exchange_assets("laptop", config, {"op": "verify_ball_model", "model": ball_model})
                self.ball_model_verification = {"model": planner["configured_model"], "planner": planner["runtime"],
                                                "packetizer": packetizer["runtime"]}

    def kill_all_and_collect(
        self, config: LifecycleConfig, session_id: str, event_callback,
        mode: str = "OPTITRACK", collect: bool = True
    ) -> str:
        # collect=False: the caller copies the recording in the background (LogCollector).
        validate_session_id(session_id)
        laptop, laptop_helper = self._laptop(config)
        mdu = f"{ROBOT_USER}@{config.mdu_internal_ip}"
        motive_arg = config.motive_ip or "NONE"
        common = [
            session_id,
            config.laptop_wifi_ip,
            config.hdu_wifi_ip,
            config.mdu_internal_ip,
            motive_arg,
            config.table_side,
        ]
        commands = (
            ("RUNNER_HAL", self._ssh(mdu, LIFECYCLE_HELPER, "stop-mdu", *common), 45.0),
            ("PLANNER_BASE", [LIFECYCLE_HELPER, "stop-hdu", *common], 40.0),
            # Run after both STOP helpers; failure must still allow collection.
            # The helper polls live vendor FSM/app state for at most 120 s.
            ("VENDOR_RESTORE", self._ssh(mdu, LIFECYCLE_HELPER, "verify-vendor-mdu", *common), 135.0),
            ("COLLECT", self._ssh(laptop, laptop_helper, "stop-capture-laptop", *common), 30.0),
            ("COLLECT", self._ssh(laptop, laptop_helper, "collect", *common), 1800.0),
        )
        if mode == "KERNEL" or not collect:
            commands = tuple(item for item in commands if item[0] != "COLLECT")
        errors: list[str] = []
        collection_reason = "COLLECTION_RESULT_MISSING"
        for step, argv, timeout_s in commands:
            # CONTROL_STOPPED: Runner, HAL and Planner have all confirmed their stop.
            event_callback(HelperEvent(step=step, state="KILLING", reason=(
                "CONTROL_STOPPED" if step == "VENDOR_RESTORE" and not errors else "REQUESTED")))
            try:
                output = self._invoke(
                    list(argv), timeout_s=timeout_s, event_callback=event_callback
                )
                if step == "COLLECT":
                    for raw_line in output.splitlines():
                        event = parse_helper_event(raw_line)
                        if event is not None and event.step == "COLLECT":
                            collection_reason = event.reason
            except (LifecycleFailure, subprocess.TimeoutExpired) as exc:
                if step == "VENDOR_RESTORE" and any(
                        reason in str(exc) for reason in ("VENDOR_SM_NOT_READY", "VENDOR_SM_FAILED")):
                    # One bounded automatic repair (2026-11-18): an HDU vendor module that
                    # stopped reporting kept the restarted MDU state machine out of Ready.
                    # Restart only the silent allowlisted HDU modules and the MDU vendor
                    # stack, then verify again; otherwise a paired reboot is required.
                    repair_error = None
                    for repair_step, repair_argv, repair_timeout_s in (
                        ("VENDOR_REPAIR", [LIFECYCLE_HELPER, "repair-vendor-hdu", *common], 60.0),
                        ("VENDOR_REPAIR", self._ssh(mdu, LIFECYCLE_HELPER, "restart-vendor-mdu", *common), 90.0),
                        ("VENDOR_RESTORE", self._ssh(mdu, LIFECYCLE_HELPER, "verify-vendor-mdu", *common), 135.0),
                    ):
                        event_callback(HelperEvent(step=repair_step, state="KILLING", reason="REQUESTED"))
                        try:
                            self._invoke(list(repair_argv), timeout_s=repair_timeout_s,
                                         event_callback=event_callback)
                        except (LifecycleFailure, subprocess.TimeoutExpired) as repair_exc:
                            repair_error = f"{repair_step}: {repair_exc}"
                            break
                    if repair_error is None:
                        continue
                    errors.append(f"{step}: {exc}; automatic vendor repair failed ({repair_error}); "
                                  "PAIRED_REBOOT_REQUIRED")
                    continue
                errors.append(f"{step}: {exc}")
        if errors:
            raise LifecycleFailure("; ".join(errors))
        if mode == "KERNEL":
            return "LOGS_RETAINED_ON_ROBOT"
        if not collect:
            return "LOGS_COPY_QUEUED"
        if collection_reason not in {
            "LOGS_COLLECTED",
            "PARTIAL_LOGS_COLLECTED",
            "NO_REMOTE_SESSION_LOGS",
        }:
            raise LifecycleFailure(
                f"COLLECT: helper returned {collection_reason}"
            )
        return collection_reason

    def _collect_command(self, action: str, config: LifecycleConfig, session_id: str) -> list[str]:
        validate_session_id(session_id)
        laptop, laptop_helper = self._laptop(config)
        return self._ssh(laptop, laptop_helper, action, session_id, config.laptop_wifi_ip,
                         config.hdu_wifi_ip, config.mdu_internal_ip, config.motive_ip or "NONE",
                         config.table_side)

    def collect_logs(self, config: LifecycleConfig, session_id: str, interrupted=lambda: False) -> str:
        """Copy one stopped session to the operator computer; resumable after cancel_collect."""
        self._invoke(self._collect_command("stop-capture-laptop", config, session_id),
                     timeout_s=30.0, event_callback=lambda _event: None)
        if interrupted():
            raise LifecycleFailure("COLLECT: interrupted before the copy")
        output = self._invoke(self._collect_command("collect", config, session_id),
                              timeout_s=3600.0, event_callback=lambda _event: None)
        reasons = [event.reason for event in map(parse_helper_event, output.splitlines())
                   if event is not None and event.step == "COLLECT" and event.state == "COMPLETE"]
        if not reasons or reasons[-1] not in {
                "LOGS_COLLECTED", "PARTIAL_LOGS_COLLECTED", "NO_REMOTE_SESSION_LOGS"}:
            raise LifecycleFailure("COLLECT: helper returned no collection result")
        return reasons[-1]

    def cancel_collect(self, config: LifecycleConfig, session_id: str) -> None:
        self._invoke(self._collect_command("cancel-collect", config, session_id),
                     timeout_s=12.0, event_callback=lambda _event: None)

    def reconnect_mocap(self, config: LifecycleConfig, session_id: str | None = None,
                        mode: str = "OPTITRACK") -> None:
        """Restart the receiver. A live session passes its own id so the Runner keeps accepting it."""
        target, helper = self._laptop(config)
        session_id = session_id or datetime.now(timezone.utc).strftime("model21800_%Y%m%dT%H%M%SZ")
        common = [session_id, config.laptop_wifi_ip, config.hdu_wifi_ip,
                  config.mdu_internal_ip, config.motive_ip or "NONE", config.table_side,
                  mode, "DEFAULT", config.gripper_profile, config.mocap_source,
                  config.vrpn_ip or "NONE", config.vrpn_port, config.vrpn_units, config.pants_profile,
                  config.vrpn_world_frame_confirmed, config.world_frame]
        self._invoke(self._ssh(target, "/usr/bin/env",
                                    self._packetizer_profile_env(), "HOPE_LIFECYCLE_MACHINE_ID=" + Path("/etc/machine-id").read_text().strip(),
                                    helper, "reconnect-laptop", *common),
                     # stop (<=5 s) + retire the old receiver (13 s of stages + polling) + start (~3 s)
                     timeout_s=40.0, event_callback=lambda _event: None)

    def exchange_recording(self, host: str, config: LifecycleConfig, request: dict) -> dict:
        if config.revision < 1:
            raise ValueError("confirm network configuration first")
        if host == "hdu":
            command = [LIFECYCLE_HELPER, "record-control"]
        else:
            target, helper = (self._laptop(config) if host == "laptop"
                              else (f"{ROBOT_USER}@{config.mdu_internal_ip}", LIFECYCLE_HELPER))
            command = self._ssh(target, helper, "record-control")
        result = self._run(command, input=json.dumps(request), capture_output=True,
                           text=True, timeout=8, check=False)
        if result.returncode:
            raise ValueError((result.stderr or result.stdout)[-1000:])
        return json.loads(result.stdout)

    def exchange_assets(self, host: str, config: LifecycleConfig, request: dict) -> dict:
        if config.revision < 1:
            raise ValueError("confirm network configuration first")
        target, helper = (self._laptop(config) if host == "laptop"
                          else (f"{ROBOT_USER}@{config.mdu_internal_ip}", LIFECYCLE_HELPER))
        if request.get("op") in {"read_policy_model", "select_policy_model", "verify_policy_model", "list_policy_models",
                                 "set_base_tilt"}:
            if host not in {"hdu", "mdu"}: raise ValueError("policy selection belongs to HDU and MDU")
            command = ([LIFECYCLE_HELPER, "policy-model-hdu"] if host == "hdu" else
                       self._ssh(target, helper, "policy-model-mdu"))
        elif request.get("op") in {"read_ball_model", "select_ball_model", "verify_ball_model", "inspect_ball_model"}:
            if host not in {"hdu", "laptop"}:
                raise ValueError("ball physics is only configured on HDU and Laptop")
            request = {**request, "_peer": config.laptop_wifi_ip if host == "hdu" else config.hdu_wifi_ip}
            command = ([LIFECYCLE_HELPER, "ball-model-hdu"] if host == "hdu" else
                       self._ssh(target, helper, "ball-model-laptop"))
        else:
            command = self._ssh(target, helper, f"field-assets-{host}")
        result = self._run(command,
                           input=json.dumps(request, ensure_ascii=False), capture_output=True,
                           text=True, timeout=30, check=False)
        if result.returncode:
            raise ValueError((result.stderr or result.stdout)[-1500:])
        return json.loads(result.stdout)


class LifecycleModule(MocapRecoveryMixin, RosComponent):
    def __init__(self, node, *, shared_state=None):
        RosComponent.__init__(self, node)
        self._shared_state = shared_state
        # Split deployments need the same authoritative identity evidence as
        # composed/native owners; observer scalar topics cannot prove boot ID.
        self._recovery_runner = (shared_state.runner if shared_state is not None
                                 else SharedWire(decode_runner_state, "RUNNER STATE"))
        self._admission = shared_state.admission if shared_state is not None else WorkerAdmission()
        self._rpc_workers = BoundedWorker("hope-lifecycle-rpc", capacity=2, admission=self._admission)
        self._record_workers = BoundedWorker("hope-record-rpc", capacity=2, admission=self._admission)
        self._closed = False
        self._stopping = False
        self._callback_group = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="hope-lifecycle")
        self._backend = LifecycleBackend()
        self._field = FieldOperations(CONFIG_PATH.parent / "field", self._backend.exchange_assets,
                                      recorder=DistributedRecorder(self._backend.exchange_recording, lambda: self._config,
                                          lambda: {"mdu"} if self._session_mode == "KERNEL" else {"laptop", "hdu", "mdu"}))
        self._field_busy = False
        self._field_refresh_running = False
        self._session_mode = "OPTITRACK"
        self._field_pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="hope-field")
        # The periodic checks take seconds; an operator click must never queue behind them.
        self._refresh_pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="hope-field-refresh")
        try:
            self._config = load_config(CONFIG_PATH)
            self._state = "STOPPED"
            self._last_result = "CONFIG_LOADED" if self._config.revision > 0 else "CONFIG_NOT_CONFIRMED"
        except (OSError, ValueError) as exc:
            self._config = LifecycleConfig()
            self._state = "CONFIG_ERROR"
            self._last_result = f"CONFIG_ERROR: {exc}"
        self._step = "IDLE"
        self._session_id = ""
        self._busy = False
        # STOP has confirmed Runner, HAL and Planner are down; only vendor software is still restoring.
        self._control_stopped = False
        # START restarts the mocap receiver itself; until that is done an operator reconnect would collide.
        self._start_owns_receiver = False
        self._runner_mode = ""
        self._runner_mode_received = 0.0
        self._runner_session_matches = False
        self._runner_session_matches_received = 0.0
        self._hardware_operation_lock = None
        self._player_positions = getattr(node, "native_player_positions", None) or PlayerPositions()
        self._player_position_subscriptions = [
            self.create_subscription(
                PoseStamped, f"/hope/mocap/players/{player}",
                lambda msg, name=player: self._on_player_position(name, msg),
                qos_profile_sensor_data, callback_group=self._callback_group)
            for player in (() if getattr(node, "native_player_positions", None) is not None
                           else ("UCB_P1", "UCB_P2"))
        ]
        # Read legacy candidate records for operator evidence only. Never arm,
        # latch, clear or delete them: they have no lifecycle authority.
        self._elink_fault = PersistentElinkFault(CONFIG_PATH.parent / "elink_fault.json")
        self._elink_health = ElinkHealthLatch(stale_after_s=3.0)
        self._elink_pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="hope-elink-observe")
        self._elink_observing = False
        self._elink_monitor_id = uuid.uuid4().hex
        self._elink_sequence = 0
        self._elink_observed_at = None
        try:
            self._elink_clock_boot_id = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
        except OSError:
            self._elink_clock_boot_id = ""
        self._elink_publisher = self.create_publisher(String, "/hope/elink/health", 10)
        # Trusted local audit configuration, not a browser-editable parameter.
        # Missing/unreviewed configuration reports diagnostics but never grants
        # functional readiness. Header progress is not MCU acquisition proof.
        try:
            telemetry_contract = load_telemetry_contract(
                Path("/etc/hope-foxglove/elink_telemetry.json"))
        except (OSError, ValueError) as exc:
            telemetry_contract = None
            self.get_logger().warning(f"ELink telemetry diagnostics unconfigured: {exc}")
        self._elink_telemetry = ElinkTelemetryTracker(telemetry_contract)
        self._elink_audit = {}
        self._elink_clock_qualified = False
        self._elink_clock_received = None
        self._elink_clock_guard = ClockQualificationGuard(self._elink_clock_boot_id)
        self._elink_telemetry_subscriptions = ElinkTelemetrySubscriptions(
            self, self._elink_telemetry, self._lock)
        self.create_subscription(String, "/hope/ntp/qualification", self._on_elink_clock, 1)

        self._lifecycle_publishers = {
            "state": self.create_publisher(String, "/hope/lifecycle/state", 10),
            "step": self.create_publisher(String, "/hope/lifecycle/step", 10),
            "summary": self.create_publisher(String, "/hope/lifecycle/summary", 10),
            "session": self.create_publisher(String, "/hope/lifecycle/session_id", 10),
            "result": self.create_publisher(String, "/hope/lifecycle/last_result", 10),
            "busy": self.create_publisher(Bool, "/hope/lifecycle/busy", 10),
            "revision": self.create_publisher(UInt32, "/hope/lifecycle/config/revision", 10),
            "config_status": self.create_publisher(String, "/hope/lifecycle/config/status", 10),
        }
        self._config_publishers = {
            name: self.create_publisher(
                String, f"/hope/lifecycle/config/{name}", 10
            )
            for name in CONFIG_FIELDS
        }
        # One snapshot prevents consumers combining a new profile with an old side.
        self._mocap_config_pub = self.create_publisher(
            String, "/hope/lifecycle/config/mocap", 10
        )
        self.create_service(
            SetParameters,
            "/hope/lifecycle/apply_config",
            self._worker_callback(self._apply_config, self._rpc_workers),
            callback_group=self._callback_group,
        )
        self.create_service(
            Trigger,
            "/hope/lifecycle/start",
            self._worker_callback(self._start, self._rpc_workers),
            callback_group=self._callback_group,
        )
        self.create_service(
            Trigger,
            "/hope/lifecycle/kill_all_and_collect",
            self._worker_callback(self._kill_all_and_collect, self._rpc_workers),
            callback_group=self._callback_group,
        )
        if shared_state is None:
            self.create_subscription(
                Float64MultiArray, "/hope/runner/state_hdu_flat",
                lambda message: self._recovery_runner.update(message.data),
                10, callback_group=self._callback_group,
            )
            self.create_subscription(
                String,
                "/hope/runner/mode",
                self._on_runner_mode,
                10,
                callback_group=self._callback_group,
            )
            self.create_subscription(
                Bool,
                "/hope/runner/session_matches",
                self._on_runner_session_matches,
                10,
                callback_group=self._callback_group,
            )
        self._field_publisher = self.create_publisher(String, "/hope/field/status", 10)
        self.create_service(SetParameters, "/hope/field/command",
                            self._worker_callback(self._field_command, self._field_worker),
                            callback_group=self._callback_group)
        # The pelvis-aligned Motive asset replaces the venue JSON workflow.
        # Legacy JSON import/export remains an explicit maintenance API; do not
        # poll or adopt an old file into the default asset-based session.
        self._field_snapshot = CachedCall("hope-field-status", self._field.status,
                                          {"error": "field status pending"})
        self._publish_timer = self.create_timer(0.5, self._publish)
        self._refresh_timer = self.create_timer(15.0, self._refresh_ball_models)
        self._elink_timer = self.create_timer(1.0, self._observe_elink)
        self._init_mocap_recovery()
        self._time_calibration_busy = False
        self.create_subscription(Bool, "/hope/lifecycle/time_calibration/busy",
                                 self._on_time_calibration_busy, 10, callback_group=self._callback_group)
        self._log_collector = LogCollector(
            CONFIG_PATH.parent / "pending_log_copies.json", self._copy_logs, self._cancel_log_copy,
            self._log_copy_allowed, lambda text: self.get_logger().warning(text))
        self._log_copy_timer = self.create_timer(1.0, self._log_collector.tick)
        self._recovery_receipt = None
        self._session_receipt = SessionReceipt(CONFIG_PATH.parent / "operations_session.json", self._elink_clock_boot_id)
        try:
            receipt = self._session_receipt.load(self._config)
            if receipt is not None:
                self._state, self._step = "FAILED", "RECOVERY_IDENTITY_PENDING"
                self._session_id, self._session_mode = receipt["session"], receipt["mode"]
                self._recovery_receipt = receipt
                self._last_result = "MANAGED_RECOVERY_REQUIRED: explicit cleanup needs fresh matching Runner identity"
                self._hardware_operation_lock = try_acquire_hardware_operation_lock()
        except (OSError, ValueError) as exc:
            self.get_logger().warning(f"Session recovery receipt unavailable; no automatic adoption: {exc}")
        if self._config.revision > 0:
            self._field.recorder.stop(wait=False)  # default OFF after supervisor restart

    @staticmethod
    def _string(value: str) -> String:
        message = String()
        message.data = value
        return message

    @telemetry_callback
    def _publish(self) -> None:
        with self._lock:
            config = self._config
            state = self._state
            step = self._step
            session_id = self._session_id
            busy = self._busy
            result = self._last_result
            draining = self._stopping
            self._elink_sequence += 1
            elink = self._elink_status_locked(time.monotonic())
        try:
            owner_status(config, state, busy or self._field_busy or draining)
        except OSError as exc:
            self.get_logger().warning(f"Configuration owner heartbeat unavailable: {exc}")
        self._lifecycle_publishers["config_status"].publish(
            self._string(json.dumps(read_status(config), sort_keys=True)))
        self._elink_publisher.publish(self._string(json.dumps(elink, sort_keys=True)))
        field_status = dict(self._field_snapshot.poll())
        if self._field_snapshot.error:
            field_status["error"] = self._field_snapshot.error
        field_status["busy"] = self._field_busy
        field_status["draining"] = draining
        # Native reads are IPC round trips, never lifecycle-lock critical
        # sections. The Python cache still shares its lock with pose updates.
        with (nullcontext() if getattr(self._player_positions, "status_threadsafe", False) is True else self._lock):
            field_status["player_positions"] = self._player_positions.status(time.monotonic())
        field_status["mocap_recovery"] = self._mocap_recovery_status()
        field_status["log_collection"] = self._log_collector.status()
        with self._lock:
            field_status["assets_editable"] = self._assets_editable_locked()
        field_status["elink_observation"] = elink
        field_status["ball_model_verification"] = (getattr(self._backend, "ball_model_verification", None)
                                                     if state == "RUNNING" else None)
        field_wire = json.dumps(field_status, ensure_ascii=False)
        if self._shared_state is not None:
            self._shared_state.set_field_status(field_wire, field_status)
        self._field_publisher.publish(self._string(field_wire))
        self._lifecycle_publishers["state"].publish(self._string(state))
        self._lifecycle_publishers["step"].publish(self._string(step))
        self._lifecycle_publishers["session"].publish(self._string(session_id))
        self._lifecycle_publishers["result"].publish(self._string(result))
        self._lifecycle_publishers["summary"].publish(
            self._string(
                f"state={state} step={step} session={session_id or 'NONE'} draining={int(draining)} "
                f"config_revision={config.revision} table_side={config.table_side} "
                f"result={result}"
            )
        )
        busy_message = Bool()
        busy_message.data = busy
        self._lifecycle_publishers["busy"].publish(busy_message)
        revision_message = UInt32()
        revision_message.data = config.revision
        self._lifecycle_publishers["revision"].publish(revision_message)
        for name, value in config.values().items():
            self._config_publishers[name].publish(self._string(value))
        self._mocap_config_pub.publish(self._string(json.dumps({
            "revision": config.revision, "pants_profile": config.pants_profile,
            "table_side": config.table_side, "state": state, "busy": busy,
            "mocap_source": config.mocap_source, "motive_ip": config.motive_ip,
            "vrpn_ip": config.vrpn_ip, "vrpn_port": config.vrpn_port,
            "vrpn_units": config.vrpn_units, "world_frame": config.world_frame,
        }, sort_keys=True)))

    def _elink_status_locked(self, now: float) -> dict:
        status = self._elink_health.status(now)
        if self._state != "RUNNING":
            status.update(state="UNKNOWN", reason="ELINK_SESSION_NOT_RUNNING")
        telemetry = {"message_fresh": False, "functional_ready": False,
                     "reason": "ELINK_TELEMETRY_UNAVAILABLE", "valid_until_monotonic_s": None}
        tracker = getattr(self, "_elink_telemetry", None)
        if tracker is not None:
            qualified_at = self._elink_clock_received
            qualified = (self._elink_clock_qualified and qualified_at is not None
                         and 0 <= now - qualified_at < 3.0)
            telemetry = tracker.status(now, time.time_ns(), qualified)
            expiry = telemetry["valid_until_monotonic_s"]
            if expiry is not None and qualified_at is not None:
                # This expiry is diagnostic only. Publication cannot renew
                # source evidence, and no motion admission consumes it.
                telemetry = dict(telemetry, valid_until_monotonic_s=min(expiry, qualified_at + 3.0))
        status["functional_ready"] = bool(status["state"] == "OBSERVED"
                                          and telemetry["functional_ready"])
        return dict(status, schema_version=2, session_id=self._session_id,
                    admission_enforced=False,
                    historical_fault_reason=getattr(getattr(self, "_elink_fault", None), "reason", ""),
                    monitor_id=self._elink_monitor_id, sequence=self._elink_sequence,
                    observed_monotonic_s=self._elink_observed_at,
                    clock_boot_id=self._elink_clock_boot_id,
                    message_fresh=telemetry["message_fresh"],
                    telemetry_reason=telemetry["reason"],
                    telemetry_valid_until_s=telemetry["valid_until_monotonic_s"],
                    telemetry=telemetry)

    def _bind_elink_telemetry_locked(self, snapshot, now: float) -> None:
        tracker = getattr(self, "_elink_telemetry", None)
        if tracker is None or len(snapshot.transfer) != 1 or len(snapshot.hal) != 1:
            return
        audit = self._elink_audit
        if not isinstance(audit, dict):
            audit = {}
        hashes = audit.get("binary_sha256", {})
        if not isinstance(hashes, dict):
            hashes = {}
        profile = audit.get("hardware_profile", "")
        library_hash = hashes.get("/opt/agibot/bin/libhal_elink_pkg.so", "")
        try:
            tracker.bind_generation(
                self._session_id, snapshot.transfer[0], snapshot.hal[0], now=now,
                wall_ns=time.time_ns(), hardware_profile=profile if isinstance(profile, str) else "",
                hal_library_sha256=library_hash if isinstance(library_hash, str) else "")
        except (ValueError, TypeError, OSError) as exc:
            # Invalid optional identity/time evidence cannot veto START or
            # terminate the runtime observer. Keep readiness unavailable.
            tracker.unbind_generation()
            self.get_logger().warning(f"ELink telemetry binding unavailable; diagnostics only: {exc}")

    def _on_elink_clock(self, message: String) -> None:
        with self._lock:
            now = time.monotonic()
            self._elink_clock_guard.update(message.data, now)
            self._elink_clock_qualified, self._elink_clock_received = self._elink_clock_guard.status(now)

    def _observe_elink(self) -> None:
        with self._lock:
            if self._stopping or self._closed or self._state != "RUNNING" or self._busy or self._elink_observing:
                return
            self._elink_observing = True
            config, session_id = self._config, self._session_id
        try:
            self._elink_pool.submit(self._run_elink_observation, config, session_id)
        except RuntimeError:
            with self._lock:
                self._elink_observing = False
                self._elink_health.unavailable("ELINK_OBSERVER_UNAVAILABLE", time.monotonic())

    def _run_elink_observation(self, config: LifecycleConfig, session_id: str) -> None:
        started = time.monotonic()
        snapshot, error = None, None
        try:
            snapshot = self._backend.observe_elink(config)
        except (ProbeError, OSError, ValueError) as exc:
            error = str(exc) or "ELINK_OBSERVATION_UNAVAILABLE"
        finally:
            with self._lock:
                self._elink_observing = False
                # A delayed worker from a prior session or STOP cannot revive it.
                if self._state != "RUNNING" or self._session_id != session_id:
                    return
                self._elink_sequence += 1
                self._elink_observed_at = started
                # Runtime monitoring is observational. Re-evaluate the latest
                # snapshot instead of retaining a process-lifetime fault after
                # recovery. Identity changes are exposed by the generation ID,
                # not treated as proof that ELink is still broken.
                self._elink_health = ElinkHealthLatch(stale_after_s=3.0)
                if snapshot is None:
                    self._elink_health.unavailable(error or "ELINK_OBSERVATION_FAILED", started)
                else:
                    self._elink_health.observe(snapshot, started)
                status = self._elink_health.status(time.monotonic())
                if status["state"] == "OBSERVED":
                    self._bind_elink_telemetry_locked(snapshot, started)
                # Never stop, restart, latch an admission fault, or alter the
                # lifecycle mode from this diagnostic callback.

    def _assets_editable_locked(self) -> bool:
        """Model, ball, mode and CSV only need Runner and Planner down, not the vendor restore."""
        return (self._state == "STOPPED" and not self._busy
                or self._state == "KILLING" and self._control_stopped)

    def _on_time_calibration_busy(self, message: Bool) -> None:
        with self._lock:
            self._time_calibration_busy = bool(message.data)

    def _log_copy_allowed(self) -> bool:
        # The copy fills the WiFi that carries live mocap and clock measurements.
        with self._lock:
            return (self._state == "STOPPED" and not self._busy and not self._time_calibration_busy
                    and not self._stopping and not self._closed and self._config.revision > 0)

    def _copy_logs(self, session: str, interrupted) -> str:
        # Cancel must reach the computer that is copying, also after an address change.
        self._log_copy_config = self._config
        return self._backend.collect_logs(self._log_copy_config, session, interrupted)

    def _cancel_log_copy(self, session: str) -> None:
        self._backend.cancel_collect(self._log_copy_config, session)

    def _refresh_ball_models(self) -> None:
        with self._lock:
            editable = self._assets_editable_locked()
            if (self._stopping or self._closed or (self._busy and not editable) or self._field_busy
                    or self._field_refresh_running or self._config.revision < 1):
                return
            self._field_refresh_running = True
            config = self._config
            verify_policy_inventory = editable
        def refresh():
            try:
                # Hashing all installed Runner bundles belongs to the stopped
                # selection window; do not add MDU CPU/I/O load during play.
                if verify_policy_inventory:
                    self._field.refresh_policy_models(config)
                self._field.refresh_ball_models(config)
            finally:
                with self._lock:
                    self._field_refresh_running = False
        # Admission and submit share the close lock; no refresh can land
        # after close has started shutting down the asset worker.
        with self._lock:
            if self._stopping or self._closed:
                self._field_refresh_running = False
                return
            try:
                self._refresh_pool.submit(refresh)
            except RuntimeError:
                self._field_refresh_running = False

    def _refresh_field(self) -> None:
        with self._lock:
            if self._stopping or self._closed or self._field_busy or self._field_refresh_running or self._config.revision < 1:
                return
            self._field_refresh_running = True
            config = self._config
        def refresh():
            try:
                self._field.refresh(config)
            finally:
                with self._lock:
                    self._field_refresh_running = False
        with self._lock:
            if self._stopping or self._closed:
                self._field_refresh_running = False
                return
            try:
                self._refresh_pool.submit(refresh)
            except RuntimeError:
                self._field_refresh_running = False

    def _field_worker(self, request):
        # Recording must not wait behind laptop SSH, configuration reconnects,
        # or CSV uploads. Parsing/validation still happens in _field_command.
        try:
            raw = request.parameters[0].value.string_value if len(request.parameters) == 1 else ""
            if len(raw) <= 4096:
                payload = json.loads(raw)
                if payload.get("op") in {"record_on", "record_off"}:
                    return self._record_workers
        except (ValueError, AttributeError, TypeError, RecursionError):
            pass
        return self._rpc_workers

    def _field_command(self, request, response):
        try:
            if (len(request.parameters) != 1 or request.parameters[0].name != "request"
                    or request.parameters[0].value.type != ParameterType.PARAMETER_STRING):
                raise ValueError("expected one string parameter named request")
            raw = request.parameters[0].value.string_value
            if len(raw.encode()) > 9 * 1024 * 1024:
                raise ValueError("field request exceeds 9 MiB")
            payload = json.loads(raw)
            if payload.get("op") == "reconnect_mocap":
                if set(payload) != {"op"}:
                    raise ValueError("reconnect_mocap accepts no configuration overrides")
                result = self._request_mocap_reconnect(automatic=False)
                response.results = [SetParametersResult(successful=True, reason=json.dumps(result))]
                return response
            if payload.get("op") in {"record_on", "record_off"}:
                # OFF must never wait behind a laptop SSH refresh or CSV upload.
                with self._lock:
                    config = self._config
                result = self._field.command(payload, config, stopped=False)
                response.results = [SetParametersResult(successful=True, reason=json.dumps(result))]
                return response
            with self._lock:
                if self._field_busy:
                    raise ValueError("another field operation is in progress")
                stopped = self._assets_editable_locked()
                config = self._config
                self._field_busy = True
            try:
                # Operator changes share one worker. FieldOperations.changing()
                # discards a refresh that overlapped, so it cannot overwrite a
                # just-loaded file's receipt or label.
                if payload.get("op") in {"set_mode", "upload_csv", "use_default_csv"}:
                    # Kernel Mode selections never queue behind laptop SSH.
                    result = self._field.command(payload, config, stopped=stopped)
                else:
                    result = self._field_pool.submit(
                        self._field.command, payload, config, stopped=stopped).result()
            finally:
                with self._lock:
                    self._field_busy = False
            if payload.get("op") == "set_policy_model":
                self._refresh_ball_models()  # keep the list selectable; the next timer may be 15 s away
            response.results = [SetParametersResult(successful=True, reason=json.dumps(result, ensure_ascii=False))]
        except (OSError, ValueError, KeyError, TypeError, AttributeError, subprocess.SubprocessError) as exc:
            response.results = [SetParametersResult(successful=False, reason=str(exc))]
        return response

    def _apply_config(self, request, response):
        with self._lock:
            if self._busy or self._field_busy or self._state not in {"STOPPED", "CONFIG_ERROR"}:
                reason = "configuration can only be confirmed while the lifecycle is stopped"
                response.results = [
                    SetParametersResult(successful=False, reason=reason)
                    for _parameter in request.parameters
                ]
                return response
            current = self._config
        updates: list[tuple[str, object]] = []
        for parameter in request.parameters:
            if parameter.value.type != ParameterType.PARAMETER_STRING:
                reason = f"{parameter.name} must use PARAMETER_STRING"
                response.results = [
                    SetParametersResult(successful=False, reason=reason)
                    for _parameter in request.parameters
                ]
                return response
            updates.append((parameter.name, parameter.value.string_value))
        operation_lock = None
        saved = False
        unchanged = False
        reconnect = False
        claimed = False
        try:
            proofs = [value for name, value in updates if name == "connection_identity"]
            if len(proofs) > 1:
                raise ValueError("duplicate connection identity")
            updated = apply_config_updates(current, [(name, value) for name, value in updates
                                                     if name != "connection_identity"])
            # Confirming the saved values again is a runtime repair (e.g. restart a missing
            # mocap receiver), not a new configuration: keep the revision, do not rewrite it.
            unchanged = current.revision > 0 and updated.values() == current.values()
            if unchanged:
                updated = current
            migrating = current.revision > 0 and any(getattr(current, key) != getattr(updated, key)
                                                     for key in ("hdu_wifi_ip", "laptop_wifi_ip", "operator_profile"))
            with self._lock:
                if self._config is not current or self._busy or self._field_busy or self._state not in {"STOPPED", "CONFIG_ERROR"}:
                    raise ValueError("state changed while confirming configuration; retry")
                operation_lock = try_acquire_hardware_operation_lock()
                if operation_lock is None:
                    raise ValueError("another hardware operation is in progress")
                self._field_busy = True
                claimed = True
                reconnect = any(getattr(current, name) != getattr(updated, name) for name in (
                    "operator_profile", "hdu_wifi_ip", "laptop_wifi_ip", "motive_ip", "vrpn_ip", "mocap_source", "vrpn_port",
                    "vrpn_units", "pants_profile", "table_side", "world_frame",
                    "vrpn_world_frame_confirmed")) or "MOCAP_FAILED" in self._last_result or not read_status(current)["applied"]
            if migrating:
                validate_network_migration(current, updated, proofs[0] if proofs else "")
            if not unchanged:
                save_config_atomic(CONFIG_PATH, updated)
                saved = True
            with self._lock:
                self._config = updated
                self._state = "STOPPED"
                self._last_result = (f"CONFIG_UNCHANGED_REVISION_{updated.revision}" if unchanged
                                     else f"CONFIG_SAVED_REVISION_{updated.revision}")
            mode_error = ""
            try:
                self._field.follow_mocap_source(current, updated)
            except (OSError, ValueError, KeyError, TypeError, subprocess.SubprocessError) as exc:
                mode_error = str(exc)  # The saved configuration stands; still bring the receiver in line.
            if reconnect:
                with self._field.changing():
                    self._field_pool.submit(self._backend.reconnect_mocap, updated).result()
            if mode_error:
                raise RunModeNotSwitched(mode_error)
            with self._lock:
                self._last_result = (f"CONFIG_UNCHANGED_REVISION_{updated.revision}" if unchanged
                                     else f"CONFIG_SAVED_PENDING_RUNTIME_REVISION_{updated.revision}")
            reason = ("CONFIG_UNCHANGED: same values as revision "
                      f"{updated.revision}; runtime re-checked on /hope/lifecycle/config/status" if unchanged
                      else "Configuration saved; awaiting runtime readback on /hope/lifecycle/config/status")
            response.results = [SetParametersResult(successful=True, reason=reason) for _ in request.parameters]
        except RunModeNotSwitched as exc:
            with self._lock:
                self._last_result = f"CONFIG_SAVED_MODE_FAILED: {exc}"
            reason = f"Configuration saved; the run mode did not follow the mocap system: {exc}"
            response.results = [SetParametersResult(successful=False, reason=reason) for _ in request.parameters]
        except (OSError, ValueError, LifecycleFailure, subprocess.SubprocessError) as exc:
            reason = (f"Configuration saved; mocap connection failed: {exc}" if saved
                      else f"CONFIG_UNCHANGED: mocap connection failed: {exc}" if unchanged and reconnect
                      else str(exc))
            if saved or (unchanged and reconnect):
                with self._lock:
                    self._last_result = f"CONFIG_SAVED_MOCAP_FAILED: {exc}"
            response.results = [SetParametersResult(successful=False, reason=reason) for _ in request.parameters]
        finally:
            if claimed:
                with self._lock:
                    self._field_busy = False
            release_hardware_operation_lock(operation_lock)
        return response

    def _on_event(self, event) -> None:
        with self._lock:
            self._step = event.step
            self._last_result = f"{event.state}:{event.reason}"
            if (event.step, event.state, event.reason) == ("HAL", "STARTING", "REQUESTED"):
                # START's laptop steps (receiver restart, packetizer check) all precede HAL.
                self._start_owns_receiver = False

    def _on_runner_mode(self, message: String) -> None:
        with self._lock:
            self._runner_mode = str(message.data)
            self._runner_mode_received = time.monotonic()

    def _on_player_position(self, player, message):
        p, q, stamp = message.pose.position, message.pose.orientation, message.header.stamp
        with self._lock:
            self._player_positions.update(
                player, (p.x, p.y, p.z), (q.x, q.y, q.z, q.w),
                int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec),
                message.header.frame_id, time.monotonic())

    def _on_runner_session_matches(self, message: Bool) -> None:
        with self._lock:
            self._runner_session_matches = bool(message.data)
            self._runner_session_matches_received = time.monotonic()

    def _wait_for_authoritative_runner(self) -> None:
        """Require fresh Runner-owned PASSIVE state for the current session."""
        deadline = time.monotonic() + RUNNER_START_VERIFY_TIMEOUT_S
        with self._lock:
            self._step = "RUNNER_VERIFY"
            self._last_result = "WAITING_FOR_AUTHORITATIVE_RUNNER_PASSIVE"
        while time.monotonic() < deadline:
            now = time.monotonic()
            if self._shared_state is not None:
                snapshot = self._shared_state.runner.snapshot()
                runner = snapshot.value
                mode = runner.run_mode if runner is not None else "UNKNOWN"
                mode_fresh = (snapshot.received_ns > 0 and
                              now - snapshot.received_ns * 1e-9 <= RUNNER_STATE_FRESHNESS_S)
                with self._lock:
                    session_id = self._session_id
                session_matches = bool(runner is not None and session_id and
                                       runner.session_fingerprint == runner_session_fingerprint(session_id))
                session_matches_fresh = mode_fresh
            else:
                with self._lock:
                    mode = self._runner_mode
                    mode_fresh = (self._runner_mode_received > 0.0 and
                                  now - self._runner_mode_received <= RUNNER_STATE_FRESHNESS_S)
                    session_matches = self._runner_session_matches
                    session_matches_fresh = (
                        self._runner_session_matches_received > 0.0 and
                        now - self._runner_session_matches_received <= RUNNER_STATE_FRESHNESS_S)
            if (
                mode_fresh
                and mode == "PASSIVE"
                and session_matches_fresh
                and session_matches
            ):
                return
            time.sleep(0.1)
        raise LifecycleFailure(
            "authoritative Runner did not publish fresh PASSIVE state "
            "matching the managed session within 15 seconds"
        )

    def _start(self, _request, response):
        if getattr(self, "_recovery_receipt", None) is not None:
            # Recovery after a process loss must not turn START into an implicit
            # STOP of a live robot. Explicit cleanup is required first.
            response.success = False
            response.message = "MANAGED_RECOVERY_REQUIRED: use explicit cleanup; START was not replayed"
            return response
        # A Kernel session never contacts the operator computer, so its START is admitted on the HDU
        # audit alone (a missing laptop mocap receiver must not block it). _run_start re-checks the
        # full audit if the mode is no longer KERNEL when the session is actually selected.
        field = getattr(self, "_field", None)
        kernel_admission = field is not None and field.status().get("mode") == "KERNEL"
        with self._lock:
            if self._busy or self._field_busy or self._state not in {"STOPPED", "FAILED"}:
                response.success = False
                response.message = f"lifecycle start rejected in state {self._state}"
                return response
            if self._config.revision < 1:
                response.success = False
                response.message = (
                    "confirm the three Runner IPv4 fields and table side before starting"
                )
                return response
            # A FAILED START first cleans up the old session, which may contact the laptop:
            # only a failed Kernel session's cleanup may be admitted without the laptop audit.
            kernel_admission = kernel_admission and (
                self._state == "STOPPED" or self._session_mode == "KERNEL")
            try:
                require_applied(self._config, laptop=not kernel_admission)
            except ValueError as exc:
                response.success = False
                response.message = str(exc)
                return response
            previous_state = self._state
            previous_session = self._session_id
            previous_mode = self._session_mode
            cleanup_session = previous_session if previous_state == "FAILED" else None
            if previous_state == "FAILED" and not cleanup_session:
                response.success = False
                response.message = "failed session identity is missing; cannot safely clean up"
                return response
            try:
                # A failed managed START retains this lock until cleanup succeeds.
                operation_lock = self._hardware_operation_lock
                if operation_lock is None:
                    operation_lock = try_acquire_hardware_operation_lock()
            except OSError as exc:
                response.success = False
                response.message = f"hardware-operation interlock unavailable: {exc}"
                return response
            if operation_lock is None:
                response.success = False
                response.message = (
                    "another lifecycle or time-calibration operation owns the interlock"
                )
                return response
            try:
                require_applied(self._config, laptop=not kernel_admission)
            except ValueError as exc:
                if self._hardware_operation_lock is None:
                    release_hardware_operation_lock(operation_lock)
                response.success = False
                response.message = str(exc)
                return response
            config = self._config
            session_id = datetime.now(timezone.utc).strftime("model21800_%Y%m%dT%H%M%SZ")
            self._busy = True
            self._control_stopped = False
            self._start_owns_receiver = True
            self._state = "KILLING" if cleanup_session else "STARTING"
            self._step = "RECOVERY_CLEANUP" if cleanup_session else "SESSION"
            self._session_id = cleanup_session or session_id
            self._last_result = "START_RECOVERY_ACCEPTED" if cleanup_session else "START_ACCEPTED"
            self._hardware_operation_lock = operation_lock
        try:
            self._pool.submit(self._run_start, config, session_id, cleanup_session, previous_mode,
                              kernel_admission)
        except Exception as exc:  # noqa: BLE001 - hardware has not changed yet
            with self._lock:
                self._busy = False
                self._state = previous_state
                self._step = "RECOVERY_CLEANUP" if cleanup_session else "IDLE"
                self._session_id = previous_session
                self._last_result = f"START_SUBMIT_FAILED: {type(exc).__name__}"
                if not cleanup_session:
                    release_hardware_operation_lock(self._hardware_operation_lock)
                    self._hardware_operation_lock = None
            response.success = False
            response.message = f"cannot start lifecycle worker: {exc}"
            return response
        response.success = True
        response.message = f"start accepted for {session_id}; follow lifecycle state topics"
        return response

    def _run_start(self, config: LifecycleConfig, session_id: str,
                   cleanup_session: str | None = None, cleanup_mode: str = "OPTITRACK",
                   kernel_admission: bool = False) -> None:
        recovering = cleanup_session is not None
        mutation_started = False

        def before_mutation():
            nonlocal mutation_started
            receipt = getattr(self, "_session_receipt", None)
            if receipt is not None:
                try:
                    receipt.record(cleanup_session if recovering else session_id,
                                   cleanup_mode if recovering else self._session_mode, config)
                except (OSError, ValueError) as exc:
                    self.get_logger().warning(f"Session receipt unavailable; operation unchanged: {exc}")
            # Queue the copy now: a session that ends in a power-off instead of STOP is copied too.
            if (cleanup_mode if recovering else self._session_mode) != "KERNEL":
                self._log_collector.add(cleanup_session if recovering else session_id)
            with self._lock:
                _suspend_elink_telemetry(self)
                mutation_started = True

        try:
            # The state already left STOPPED, so no new copy can begin behind this.
            self._log_collector.pause()
            if recovering:
                before_mutation()
                self._field.recorder.stop(wait=False)
                # False: copied in the background after the next STOP, not before this START.
                self._backend.kill_all_and_collect(
                    config, cleanup_session, self._on_event, cleanup_mode, False)
                _retire_session_receipt(self)
                # Never release the operation lock between cleanup and retry.
                recovering = False
                # Cleanup has confirmed the old hardware session is stopped.
                # A new preflight rejection is not a failed hardware startup.
                mutation_started = False
            with self._lock:
                self._state = "STARTING"
                self._session_id = session_id
                self._step = "PREFLIGHT"
                self._elink_audit = {}
            # START establishes a PASSIVE session using the saved table side.
            # Live player visibility is diagnostic, not a startup prerequisite;
            # Runner motion admission and localization checks remain authoritative.
            mode, csv_sha = self._field.runner_selection(config)
            if kernel_admission and mode != "KERNEL":
                # Admitted as Kernel, but the selected mode changed: apply the complete audit.
                require_applied(config)
            self._session_mode = mode
            self._backend.start(config, session_id, self._on_event, mode, csv_sha,
                                ball_model=self._field.status().get("ball_model"),
                                before_mutation=before_mutation)
            self._wait_for_authoritative_runner()
            receipt = getattr(self, "_session_receipt", None)
            if receipt is not None:
                try:
                    snapshot = self._recovery_runner.snapshot()
                    runner_boot = None
                    try:
                        SessionReceipt.verify({"session": session_id, "runner_boot": None},
                                              snapshot, time.monotonic_ns())
                        runner_boot = snapshot.value.boot_id
                    except ValueError:
                        # In a split layout scalar readiness may precede the
                        # raw packet. Never pin an old/unrelated boot, or make
                        # receipt enrichment a new START admission condition.
                        pass
                    receipt.record(session_id, mode, config, runner_boot)
                except (OSError, ValueError, RuntimeError) as exc:
                    self.get_logger().warning(f"Runner receipt unavailable; operation unchanged: {exc}")
            if hasattr(self, "_elink_health"):
                # Every probe has its own 2 s deadline; three attempts plus
                # two 250 ms gaps bound initial UNKNOWN settling to <=6.5 s.
                # A definite observed fault is never retried away.
                for attempt in range(3):
                    started = time.monotonic()
                    candidate = ElinkHealthLatch(stale_after_s=3.0)
                    try:
                        snapshot = self._backend.observe_elink(config)
                        candidate.observe(snapshot, started)
                    except (ProbeError, OSError, ValueError) as exc:
                        candidate.unavailable(str(exc) or "ELINK_OBSERVATION_UNAVAILABLE", started)
                    status = candidate.status(time.monotonic())
                    if status["state"] == "FAULT":
                        raise LifecycleFailure("ELINK_START_PROCESS_FAULT: " + status["reason"])
                    if status["state"] == "OBSERVED":
                        break
                    if attempt < 2:
                        time.sleep(0.25)
                else:
                    raise LifecycleFailure("ELINK_START_OBSERVATION_UNAVAILABLE: " + status["reason"])
                try:
                    audit = self._backend.audit_elink(config)
                    if not isinstance(audit, dict):
                        audit = {}
                except (OSError, ValueError, subprocess.SubprocessError) as exc:
                    audit = {}
                    self.get_logger().warning(f"ELink telemetry audit unavailable; diagnostics only: {exc}")
                with self._lock:
                    self._elink_audit = audit
                    self._elink_health = candidate
                    self._elink_observed_at = started
                    self._elink_sequence += 1
                    self._bind_elink_telemetry_locked(snapshot, time.monotonic())
        except (LifecycleFailure, OSError, ValueError, subprocess.TimeoutExpired) as exc:
            self.get_logger().error(
                f"Lifecycle start failed for {session_id}: {exc}"
            )
            with self._lock:
                managed_recovery = "MANAGED_" in str(exc)
                if not mutation_started and not managed_recovery and not recovering:
                    self._state = "STOPPED"
                    self._session_id = ""
                    self._last_result = f"PREFLIGHT_REJECTED: {(str(exc).strip().splitlines() or [type(exc).__name__])[-1][-300:]}"
                    release_hardware_operation_lock(
                        self._hardware_operation_lock
                    )
                    self._hardware_operation_lock = None
                else:
                    self._state = "FAILED"
                    prefix = "START_CLEANUP_FAILED" if recovering else "MANAGED_RECOVERY_REQUIRED" if managed_recovery else "START_FAILED"
                    if managed_recovery:
                        try:
                            previous_session = validate_session_id(
                                Path("/tmp/hope_model21800_session_id")
                                .read_text(encoding="utf-8")
                                .strip()
                            )
                        except (OSError, ValueError):
                            pass
                        else:
                            self._session_id = previous_session
                    self._last_result = f"{prefix}: {(str(exc).strip().splitlines() or [type(exc).__name__])[-1][-280:]}"
                self._busy = False
            return
        except Exception as exc:  # noqa: BLE001 - never leave hardware lifecycle busy
            self.get_logger().error(
                f"Unexpected lifecycle start failure for {session_id}: "
                f"{type(exc).__name__}: {exc}"
            )
            with self._lock:
                self._state = "FAILED"
                self._last_result = (
                    f"START_INTERNAL_ERROR: {type(exc).__name__}: {str(exc)[:240]}"
                )
                self._busy = False
            return
        with self._lock:
            # Preserve the comparison evidence for each normal hardware session.
            # Record OFF remains an explicit operator override for this session;
            # a supervisor restart alone must never start capture or hardware.
            if os.environ.get("HOPE_AUTO_RECORD_ON_START", "1") == "1":
                try:
                    self._field.recorder.start()
                except Exception as exc:  # capture must not change control state
                    self.get_logger().error(f"Automatic recording start failed: {exc}")
            self._state = "RUNNING"
            self._step = "RUNNER"
            self._last_result = "START_COMPLETE_RUNNER_PASSIVE"
            self._busy = False

    def _kill_all_and_collect(self, _request, response):
        recovered = getattr(self, "_recovery_receipt", None)
        if recovered is not None:
            try:
                # IPC remains outside lifecycle locks. Read-only validation;
                # normal STOP's semantics are unchanged for an owned session.
                SessionReceipt.verify(recovered, self._recovery_runner.snapshot(), time.monotonic_ns())
            except (OSError, ValueError, RuntimeError) as exc:
                response.success, response.message = False, str(exc)
                return response
        with self._lock:
            if self._busy or self._state not in {"RUNNING", "FAILED"}:
                response.success = False
                response.message = f"kill rejected in state {self._state}"
                return response
            if not self._session_id:
                response.success = False
                response.message = "no managed session is available"
                return response
            if recovered is not None and self._hardware_operation_lock is None:
                try:
                    self._hardware_operation_lock = try_acquire_hardware_operation_lock()
                except OSError as exc:
                    response.success, response.message = False, f"recovery interlock unavailable: {exc}"
                    return response
                if self._hardware_operation_lock is None:
                    response.success, response.message = False, "another operation owns the hardware interlock"
                    return response
            config = self._config
            session_id = self._session_id
            self._busy = True
            self._control_stopped = False
            self._start_owns_receiver = False
            self._state = "KILLING"
            self._step = "RUNNER_HAL"
            self._last_result = "KILL_ACCEPTED"
        try:
            self._pool.submit(self._run_kill, config, session_id)
        except Exception as exc:  # noqa: BLE001 - managed system may still run
            with self._lock:
                self._busy = False
                self._state = "FAILED"
                self._last_result = f"KILL_SUBMIT_FAILED: {type(exc).__name__}"
            response.success = False
            response.message = f"cannot start lifecycle kill worker: {exc}"
            return response
        response.success = True
        response.message = (
            "kill accepted; managed robot processes may lose active support immediately"
        )
        return response

    def _run_kill(self, config: LifecycleConfig, session_id: str) -> None:
        def on_event(event):
            self._on_event(event)
            if event.reason == "CONTROL_STOPPED":
                with self._lock:
                    self._control_stopped = True
                self._refresh_ball_models()  # the operator can pick the next model during vendor restore

        try:
            with self._lock:
                _suspend_elink_telemetry(self)
            self._field.recorder.stop(wait=False)
            if self._session_mode != "KERNEL":
                self._log_collector.add(session_id)
            # False: the recording is copied in the background once STOPPED is published.
            collection_reason = self._backend.kill_all_and_collect(
                config, session_id, on_event, self._session_mode, False
            )
        except (LifecycleFailure, OSError, ValueError, subprocess.TimeoutExpired) as exc:
            self.get_logger().error(
                f"Lifecycle kill failed for {session_id}: {exc}"
            )
            with self._lock:
                self._state = "FAILED"
                self._last_result = f"KILL_FAILED: {str(exc)[:320]}"
                self._busy = False
            return
        except Exception as exc:  # noqa: BLE001 - never leave hardware lifecycle busy
            self.get_logger().error(
                f"Unexpected lifecycle kill failure for {session_id}: "
                f"{type(exc).__name__}: {exc}"
            )
            with self._lock:
                self._state = "FAILED"
                self._last_result = (
                    f"KILL_INTERNAL_ERROR: {type(exc).__name__}: {str(exc)[:240]}"
                )
                self._busy = False
            return
        # Retire before publishing STOPPED/releasing admission; a new START
        # must not have its new receipt deleted by the previous STOP worker.
        _retire_session_receipt(self)
        with self._lock:
            self._state = "STOPPED"
            self._step = "IDLE"
            self._recovery_receipt = None
            self._last_result = (
                "KILL_COMPLETE_AGIBOT_PM_RESTORED_" + collection_reason
            )
            self._busy = False
            release_hardware_operation_lock(self._hardware_operation_lock)
            self._hardware_operation_lock = None
        self._refresh_ball_models()

    def stop_accepting(self):
        self._admission.seal()
        with self._lock:
            self._stopping = True
        self._rpc_workers.stop_accepting()
        self._record_workers.stop_accepting()
        self._field_snapshot.stop_refreshing()
        self._refresh_timer.cancel()
        self._elink_timer.cancel()
        if hasattr(self, "_log_copy_timer"):
            self._log_copy_timer.cancel()
        if hasattr(self, "_mocap_recovery_timer"):
            self._mocap_recovery_timer.cancel()

    def close(self) -> None:
        with self._lock:
            if self._closed:
                return
            self._closed = True
        errors = []
        def finish(callback):
            try:
                callback()
                return True
            except Exception as exc:
                errors.append(exc)
                return False
        finish(self.stop_accepting)
        finish(self._rpc_workers.close)
        finish(self._record_workers.close)
        if hasattr(self, "_log_collector"):
            finish(self._log_collector.close)
        # Never release the hardware interlock while an accepted START/KILL
        # worker can still mutate the managed session.
        lifecycle_joined = finish(lambda: self._pool.shutdown(wait=True, cancel_futures=True))
        finish(lambda: self._field_pool.shutdown(wait=True, cancel_futures=True))
        finish(lambda: self._refresh_pool.shutdown(wait=True, cancel_futures=True))
        finish(self._field_snapshot.close)
        finish(lambda: self._elink_pool.shutdown(wait=True, cancel_futures=True))
        finish(self._elink_telemetry_subscriptions.close)
        finish(self._field.recorder.stop)
        if lifecycle_joined:
            with self._lock:
                release_hardware_operation_lock(self._hardware_operation_lock)
                self._hardware_operation_lock = None
        if errors:
            raise RuntimeError("lifecycle cleanup failed: " + "; ".join(str(exc) for exc in errors)) from errors[0]

    def quiescent(self):
        with self._lock:
            return (self._state in {"STOPPED", "CONFIG_ERROR"} and not self._busy
                    and not self._field_busy and not self._field_refresh_running
                    and self._hardware_operation_lock is None
                    and not self._rpc_workers.busy and not self._record_workers.busy)


class HopeLifecycleSupervisor(Node, LifecycleModule):
    """Compatibility entry point; the composed runtime uses LifecycleModule."""
    def __init__(self):
        Node.__init__(self, "hope_lifecycle_supervisor", start_parameter_services=False)
        LifecycleModule.__init__(self, self)

    def destroy_node(self):
        try:
            self.close()
        finally:
            self._admission.close()
            result = Node.destroy_node(self)
        return result


def main() -> None:
    import sys
    maintenance_flags = {"--recover-session", "--confirm-supported-stopped-wired-estop", "--confirm-vendor-restore"}
    if not any(arg.split("=", 1)[0] in maintenance_flags for arg in sys.argv[1:]):
        run_node(HopeLifecycleSupervisor)
        return
    # Local attended maintenance only. No ROS node/service and no START path.
    import argparse
    import pwd
    from hope_operations_recovery import recover_stopped_session
    parser = argparse.ArgumentParser(description="Explicit stopped-owner cleanup; never sends HOPE START or motion commands")
    parser.add_argument("--recover-session", required=True)
    parser.add_argument("--confirm-supported-stopped-wired-estop", action="store_true")
    parser.add_argument("--confirm-vendor-restore", action="store_true")
    args = parser.parse_args()
    try:
        if os.geteuid() != pwd.getpwnam(ROBOT_USER).pw_uid:
            raise ValueError(f"run as {ROBOT_USER}, not root, so helpers use the correct tmux/SSH identity")
        archived = recover_stopped_session(
            CONFIG_PATH, args.recover_session, LifecycleBackend().kill_all_and_collect,
            confirmed=args.confirm_supported_stopped_wired_estop and args.confirm_vendor_restore,
            event_callback=lambda event: print(f"{event.step} {event.state} {event.reason}", flush=True))
        print(f"Cleanup confirmed; receipt archived at {archived}. No HOPE START, motion command or E-stop reset was sent.")
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as exc:
        parser.exit(1, f"Recovery not completed; do not delete the receipt: {exc}\n")


if __name__ == "__main__":
    main()
