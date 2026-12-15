"""Persistent field selections and an explicitly owned, opt-in MCAP recorder."""
from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import signal
import subprocess
import threading
import time

from hope_policy_models import KERNEL_MODELS, MODELS, MOCAP_MODELS, PPQ004_MODELS
from hope_field_assets import atomic_write, asset_name, calibration_metadata
from hope_ball_models import PROFILES

MODES = {"OPTITRACK", "KERNEL"}
# The Console offers a model only while the verified list is at most this old.
POLICY_INVENTORY_FRESH_S = 30.0


class ManagedRecorder:
    def __init__(self, root: Path, *, popen=subprocess.Popen):
        self.root = root
        self._popen = popen
        self._process = None
        self._log = None
        self._lock = threading.RLock()
        self._operation_lock = threading.Lock()
        self.state = "OFF"
        self.output = ""
        self.error = ""

    def status(self) -> dict:
        with self._lock:
            if self.state != "STOPPING" and self._process is not None and self._process.poll() is not None:
                code = self._process.returncode
                self._process = None
                if self._log:
                    self._log.close()
                    self._log = None
                self.state = "ERROR"
                self.error = f"recorder exited unexpectedly ({code}); inspect {self.output}.log"
            # ON means storage has actually been opened, not just Popen succeeded.
            if self.state == "STARTING" and Path(self.output).is_dir():
                if any(Path(self.output).glob("*.mcap")):
                    self.state = "ON"
            return dict(state=self.state, output=self.output, error=self.error)

    def start(self) -> dict:
        with self._operation_lock, self._lock:
            self.status()
            if self._process is not None:
                return self.status()
            self.root.mkdir(parents=True, exist_ok=True)
            self.output = str(self.root / datetime.now(timezone.utc).strftime("record_%Y%m%dT%H%M%S_%fZ"))
            self.error = ""
            self._log = open(self.output + ".log", "wb")
            try:
                self._process = self._popen(
                    ["/usr/local/bin/hope-pingpong-telemetry-record"],
                    env={**os.environ, "HOPE_RECORD_OUTPUT": self.output},
                    stdin=subprocess.DEVNULL, stdout=self._log, stderr=subprocess.STDOUT,
                    start_new_session=True,
                )
            except OSError:
                self._log.close()
                self._log = None
                self.state = "ERROR"
                raise
            self.state = "STARTING"
            return self.status()

    def stop(self) -> dict:
        with self._operation_lock:
            with self._lock:
                process = self._process
                self.state = "STOPPING" if process is not None else "OFF"
            if process is not None:
                try:
                    os.killpg(process.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(process.pid, signal.SIGTERM)
                        process.wait(timeout=2)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL)
                        process.wait(timeout=2)
                    except ProcessLookupError:
                        process.wait(timeout=2)
                    self.error = "recorder required forced stop; check the last MCAP before use"
            with self._lock:
                self._process = None
                if self._log:
                    self._log.close()
                    self._log = None
                self.state = "OFF"
                return self.status()


class FieldOperations:
    def __init__(self, root: Path, exchange, *, recorder=None):
        self.root = root
        self.exchange = exchange
        self.recorder = recorder or ManagedRecorder(Path("/agibot/data/bag/hope_pingpong_telemetry"))
        self._lock = threading.RLock()
        self._data = {"mode": "OPTITRACK", "csv": None, "calibration": None, "ball_model": None, "policy_model": None,
                      # The model Kernel mode replaced; selected again on return to OptiTrack.
                      "mocap_policy_model": None,
                      # What "connect mocap" goes back to while the mocap system is None.
                      "last_mocap_source": None}
        self.ball_model_status = {"state": "CHECKING", "configured_model": None, "endpoints": {}}
        self._ball_checked_at = None
        self._policy_checked_at = None
        self._policy_config_revision = None
        # Background refreshes run beside operator changes; see changing().
        self._change_epoch = 0
        self.policy_models = {}
        self.calibration_sync = "NOT_CHECKED"
        self.error = ""
        try:
            saved = json.loads((root / "selection.json").read_text())
            if saved.get("mode") == "PURE_SERVE":
                saved["mode"] = "KERNEL"
            if saved.get("mode") not in MODES:
                raise ValueError("invalid saved operating mode")
            if saved.get("ball_model") is not None and saved["ball_model"] not in PROFILES:
                raise ValueError("invalid saved ball model")
            if saved.get("policy_model") not in (MODELS | {None}):
                raise ValueError("invalid saved policy model")
            if saved.get("mocap_policy_model") not in (MODELS | {None}):
                raise ValueError("invalid saved OptiTrack policy model")
            self._data.update({key: saved.get(key) for key in self._data})
        except FileNotFoundError:
            pass
        except (OSError, ValueError, AttributeError) as exc:
            self.error = f"cannot load saved field selections: {exc}"

    def _save(self) -> None:
        atomic_write(self.root / "selection.json", json.dumps(self._data).encode())

    def status(self) -> dict:
        with self._lock:
            ball_status = {**self.ball_model_status, "age_s":
                           None if self._ball_checked_at is None else time.monotonic() - self._ball_checked_at}
            return {**self._data, "ball_model_status": ball_status, "calibration_sync": self.calibration_sync,
                    "policy_models": self.policy_models,
                    "policy_catalog": sorted(self.policy_models),
                    "policy_models_config_revision": self._policy_config_revision,
                    "policy_models_age_s": None if self._policy_checked_at is None else time.monotonic() - self._policy_checked_at,
                    "error": self.error, "recording": self.recorder.status()}

    @contextmanager
    def changing(self):
        """Discard what any background refresh read before or during this change."""
        with self._lock:
            self._change_epoch += 1
        try:
            yield
        finally:
            with self._lock:
                self._change_epoch += 1

    def _exchange_each(self, hosts, config, request: dict) -> dict:
        """Ask every computer at the same time; returns finished futures, one per host."""
        with ThreadPoolExecutor(max_workers=len(hosts), thread_name_prefix="hope-field-io") as pool:
            return {host: pool.submit(self.exchange, host, config, dict(request)) for host in hosts}

    def refresh_policy_models(self, config) -> dict:
        """Verify both installed catalogs off the ROS publication path."""
        with self._lock:
            epoch = self._change_epoch
        endpoints = {}
        failures = {}
        for host, answer in self._exchange_each(("hdu", "mdu"), config, {"op": "list_policy_models"}).items():
            try:
                endpoints[host] = answer.result()["models"]
            except (OSError, ValueError, KeyError, TypeError, subprocess.SubprocessError) as exc:
                endpoints[host] = {}
                failures[host] = str(exc)[-400:]
        models = {}
        names = endpoints["hdu"].keys() | endpoints["mdu"].keys()
        if failures:
            with self._lock:
                names.update(self.policy_models)
        for name in sorted(names & MODELS):
            pair = [endpoints[host].get(name, {}) for host in ("hdu", "mdu")]
            errors = [f"{host}: {failures.get(host) or entry.get('reason') or 'model not installed'}"
                      for host, entry in zip(("hdu", "mdu"), pair) if entry.get("available") is not True]
            if not errors:
                keys = ("policy_sha256", "deploy_sha256", "receive_only", "required_ball_model")
                csvs = [({k: e["serve_csv"].get(k) for k in ("name", "sha256")}
                         if isinstance(e.get("serve_csv"), dict) else None) for e in pair]
                if any(pair[0].get(key) != pair[1].get(key) for key in keys) or csvs[0] != csvs[1]:
                    errors.append("HDU and MDU model/CSV identities differ")
            models[name] = {"available": not errors, "reason": "; ".join(errors),
                            "receive_only": pair[0].get("receive_only"),
                            "kernel_only": pair[0].get("kernel_only") is True, "serve_csv": pair[0].get("serve_csv"),
                            # The switch lives in the Runner slot, so only the MDU knows it.
                            "base_tilt_from_imu": pair[1].get("base_tilt_from_imu")}
        with self._lock:
            if epoch != self._change_epoch:
                # The operator may have clicked the switch after the MDU was read.
                for name in models.keys() & self.policy_models.keys():
                    models[name]["base_tilt_from_imu"] = self.policy_models[name].get("base_tilt_from_imu")
            self.policy_models = models
            self._policy_checked_at = time.monotonic()
            self._policy_config_revision = config.revision
        return self.status()

    def refresh_ball_models(self, config) -> dict:
        with self._lock:
            epoch = self._change_epoch
        endpoints = {}
        for host, answer in self._exchange_each(("hdu", "laptop"), config, {"op": "inspect_ball_model"}).items():
            try:
                endpoints[host] = answer.result()
            except (OSError, ValueError, subprocess.SubprocessError) as exc:
                endpoints[host] = {"runtime": "UNAVAILABLE", "error": str(exc)[-400:]}
        models = [e.get("configured_model") for e in endpoints.values()]
        runtimes = [e.get("runtime") for e in endpoints.values()]
        same = models[0] is not None and models[0] == models[1]
        if "UNAVAILABLE" in runtimes:
            state = "UNAVAILABLE"
        elif not same or "MISMATCH" in runtimes:
            state = "MISMATCH"
        elif all(r == "VERIFIED" for r in runtimes):
            state = "LOADED"
        else:
            state = "CONFIGURED"
        with self._lock:
            if epoch != self._change_epoch:
                return self.status()
            if self._data["ball_model"] is not None and models != [self._data["ball_model"]] * 2:
                state = "MISMATCH"
            self.ball_model_status = {"state": state, "configured_model": models[0] if same else None,
                                      "endpoints": endpoints}
            self._ball_checked_at = time.monotonic()
        return self.status()

    def refresh(self, config) -> None:
        """Adopt an existing or explicitly recomputed receipt. Never capture or start ROS."""
        with self._lock:
            epoch = self._change_epoch
        try:
            result = self.exchange("laptop", config, {"op": "read_calibration", "table_side": config.table_side})
            with self._lock:
                if epoch != self._change_epoch:
                    return
                self._adopt(result, config.table_side)
                self.calibration_sync = "LOADED" if result["calibration"] else "MISSING"
        except (OSError, ValueError, subprocess.SubprocessError) as exc:
            with self._lock:
                self.calibration_sync = "UNAVAILABLE: " + str(exc)[-240:]

    def _adopt(self, result: dict, side: str) -> None:
        metadata = result["calibration"]
        if metadata:
            metadata = calibration_metadata(result["content"], metadata["name"], side)
            archive = self.root / "calibrations" / (metadata["sha256"] + ".json")
            if not archive.exists():
                atomic_write(archive, result["content"].encode())
        if metadata != self._data["calibration"]:
            self._data["calibration"] = metadata
            self._save()

    def command(self, request: dict, config, *, stopped: bool) -> dict:
        operation = request.get("op")
        if operation in {"record_on", "record_off"}:
            return self._command(request, config, stopped=stopped)
        with self.changing():
            result = self._command(request, config, stopped=stopped)
        # Read back only after the change is closed, or the result would be discarded as stale.
        return self.refresh_ball_models(config) if operation == "set_ball_model" else result

    def _command(self, request: dict, config, *, stopped: bool) -> dict:
        operation = request.get("op")
        if operation in {"set_mode", "upload_csv", "use_default_csv", "load_calibration", "set_ball_model", "set_policy_model",
                         "set_base_tilt"} and not stopped:
            raise ValueError("stop the Runner lifecycle before changing mode, CSV or calibration")
        if operation == "set_policy_model":
            model = request.get("model")
            if model not in MODELS:
                raise ValueError("choose an installed policy model")
            if model in MOCAP_MODELS and self._data["mode"] == "KERNEL":
                raise ValueError("this policy requires OptiTrack receive mode")
            # The list the operator picked from was just verified on both boards, and
            # select_policy_model below re-hashes the chosen bundle: do not hash every bundle again.
            with self._lock:
                fresh = (self._policy_checked_at is not None
                         and time.monotonic() - self._policy_checked_at <= POLICY_INVENTORY_FRESH_S
                         and self._policy_config_revision == config.revision)
                availability = self.policy_models.get(model) if fresh else None
            if availability is None or not availability["available"]:
                availability = self.refresh_policy_models(config)["policy_models"].get(model)
            if availability is None:
                raise ValueError(f"policy bundle not installed: {model}")
            if not availability["available"]:
                raise ValueError(availability["reason"])
            hosts = ("hdu", "mdu")
            previous = {host: answer.result()["model"] for host, answer in
                        self._exchange_each(hosts, config, {"op": "read_policy_model"}).items()}
            attempted = []
            old_model = self._data["policy_model"]
            old_csv = self._data["csv"]
            identities = []
            try:
                attempted.extend(hosts)  # Both are written at once; a failure restores both.
                for answer in self._exchange_each(hosts, config, {"op": "select_policy_model", "model": model}).values():
                    result = answer.result()
                    if result.get("model") != model: raise ValueError("policy selection unconfirmed")
                    identities.append([result.get(key) for key in ("policy_sha256", "deploy_sha256")])
                if identities[0] != identities[1]: raise ValueError("HDU and MDU model identities differ")
                with self._lock:
                    self._data["policy_model"] = model
                    if result.get("receive_only"):
                        self._data["csv"] = None
                    elif result.get("serve_csv"):
                        self._data["csv"] = result["serve_csv"]
                    self._save()
            except Exception as exc:
                self._data["policy_model"] = old_model
                self._data["csv"] = old_csv
                failed = []
                for host in reversed(attempted):
                    try:
                        result = self.exchange(host, config, {"op":"select_policy_model", "model":previous[host]})
                        if result.get("model") != previous[host]: raise ValueError("rollback unconfirmed")
                    except Exception: failed.append(host)
                if failed: raise ValueError(f"policy rollback unconfirmed on {failed}: {exc}") from exc
                raise
        elif operation == "set_base_tilt":
            model, enabled = request.get("model"), request.get("enabled")
            if type(enabled) is not bool or model != self._data["policy_model"] or model not in MODELS:
                raise ValueError("choose the tilt source for the selected policy model")
            result = self.exchange("mdu", config, {"op": "set_base_tilt", "model": model, "enabled": enabled})
            if result.get("model") != model or result.get("base_tilt_from_imu") is not enabled:
                raise ValueError("the robot did not confirm the tilt source")
            with self._lock:
                if model in self.policy_models:
                    self.policy_models = {**self.policy_models,
                                          model: {**self.policy_models[model], "base_tilt_from_imu": enabled}}
        elif operation == "set_ball_model":
            model = request.get("model")
            if model not in PROFILES:
                raise ValueError("ball model must be berkeley, ppq002 or ppq004")
            hosts = ("laptop", "hdu")
            previous = {host: answer.result()["model"] for host, answer in
                        self._exchange_each(hosts, config, {"op": "read_ball_model"}).items()}
            attempted = []
            try:
                attempted.extend(hosts)  # Even a timed-out write may have committed.
                for host, answer in self._exchange_each(
                        hosts, config, {"op": "select_ball_model", "model": model}).items():
                    result = answer.result()
                    if result.get("model") != model:
                        raise ValueError(f"{host} did not confirm ball model")
                with self._lock:
                    old_model = self._data["ball_model"]
                    self._data["ball_model"] = model
                    try:
                        self._save()
                    except Exception:
                        self._data["ball_model"] = old_model
                        raise
            except Exception as exc:
                failed = []
                for host in reversed(attempted):
                    try:
                        restored = self.exchange(host, config, {"op": "select_ball_model", "model": previous[host]})
                        if restored.get("model") != previous[host]:
                            raise ValueError("rollback was not confirmed")
                    except Exception:
                        failed.append(host)
                if failed:
                    raise ValueError(f"ball model update failed; rollback unconfirmed on {failed}: {exc}") from exc
                raise
        elif operation == "set_mode":
            request = {**request, "mode": "KERNEL" if request.get("mode") == "PURE_SERVE" else request.get("mode")}
            if request.get("mode") not in MODES:
                raise ValueError("mode must be OPTITRACK or KERNEL")
            self._set_mode(request["mode"], config, stopped=stopped)
        elif operation == "upload_csv":
            name = asset_name(request.get("name"), ".csv")
            result = self.exchange("mdu", config, request)
            with self._lock:
                self._data["csv"] = {**result, "name": name}
                self._save()
        elif operation == "use_default_csv":
            default_csv = None
            if self._data["policy_model"]:
                selected = self.exchange("mdu", config, {"op": "read_policy_model"})
                if selected["model"] != self._data["policy_model"]:
                    raise ValueError("selected policy differs across endpoints")
                default_csv = selected.get("serve_csv")
            with self._lock:
                self._data["csv"] = default_csv
                self._save()
        elif operation == "load_calibration":
            calibration_metadata(request["content"], request["name"], config.table_side)
            result = self.exchange("laptop", config, {**request, "table_side": config.table_side})
            with self._lock:
                self._adopt(result, config.table_side)
                self.calibration_sync = "LOADED"
        elif operation == "export_calibration":
            self.refresh(config)
            with self._lock:
                metadata = self._data["calibration"]
                if not metadata:
                    raise ValueError("no saved calibration to export")
                content = (self.root / "calibrations" / (metadata["sha256"] + ".json")).read_text()
                return {"name": metadata["name"], "content": content}
        elif operation == "refresh_calibration":
            self.refresh(config)
        elif operation == "record_on":
            self.recorder.start()
        elif operation == "record_off":
            self.recorder.stop()
        else:
            raise ValueError("unsupported field operation")
        return self.status()

    def follow_mocap_source(self, previous, config) -> None:
        """Mocap system None is the serve test: a Kernel session that ends every serve in Stand and
        needs no operator-computer link. Any real mocap system is normal play."""
        source = config.mocap_source
        last = next((value for value in (source, previous.mocap_source) if value != "none"), None)
        with self._lock:
            if last is not None and last != self._data["last_mocap_source"]:
                self._data["last_mocap_source"] = last
                self._save()
            mode = "KERNEL" if source == "none" else "OPTITRACK"
            if mode == self._data["mode"]:
                return
        self.command({"op": "set_mode", "mode": mode}, config, stopped=True)

    def _set_mode(self, mode: str, config, *, stopped: bool) -> None:
        """Kernel mode is always reachable: a mocap-only model is swapped for an installed Kernel one
        and comes back with OptiTrack mode. The mode is saved only after the models are confirmed."""
        with self._lock:
            previous_mode, current = self._data["mode"], self._data["policy_model"]
            wanted, remembered = None, None
            if mode == "KERNEL" and current in MOCAP_MODELS:
                remembered = current
            elif mode == "KERNEL":
                remembered = self._data["mocap_policy_model"] if previous_mode == "KERNEL" else None
            elif previous_mode == "KERNEL":
                wanted = self._data["mocap_policy_model"]
        if mode == "KERNEL" and current in MOCAP_MODELS:
            installed = self.refresh_policy_models(config)["policy_models"]
            wanted = next((name for name in KERNEL_MODELS if installed.get(name, {}).get("available")), None)
            if wanted is None:
                reasons = [installed[name]["reason"] for name in KERNEL_MODELS if name in installed]
                raise ValueError("Kernel mode needs an installed 14200 Best or 14600 model"
                                 + (": " + "; ".join(reasons) if reasons else ""))
        elif wanted is not None and wanted not in self.refresh_policy_models(config)["policy_models"]:
            wanted = None  # Uninstalled meanwhile: return to OptiTrack with the current model.
        with self._lock:
            self._data["mode"] = "OPTITRACK"  # in memory only, so either model may be selected below
        try:
            if wanted is not None and wanted != current:
                self._command({"op": "set_policy_model", "model": wanted}, config, stopped=stopped)
        except Exception:
            with self._lock:
                self._data["mode"] = previous_mode
                self._save()
            raise
        with self._lock:
            self._data["mode"] = mode
            self._data["mocap_policy_model"] = remembered
            self._save()

    def runner_selection(self, config) -> tuple[str, str]:
        with self._lock:
            mode = self._data["mode"]
            csv = self._data["csv"]
            saved_model = self._data["policy_model"]
            ball_model = self._data["ball_model"]
        # The installed HDU/MDU selections are authoritative, also for a fresh or
        # migrated state file: START never trusts a saved name without both bundles.
        installed = []
        for host in ("hdu", "mdu"):
            try:
                selection = self.exchange(host, config, {"op": "read_policy_model"})
                if not isinstance(selection, dict):
                    raise ValueError("invalid policy endpoint response")
                installed.append(selection)
            except (OSError, ValueError, KeyError, TypeError, subprocess.SubprocessError) as exc:
                raise ValueError(f"{host} policy selection cannot be read; restore the policy catalog/bundle: {exc}") from exc
        absent = [v.get("catalog_installed") is False and v.get("model") is None for v in installed]
        model = None
        receive_only = False
        required_ball_model = None
        if any(absent):
            # Only an explicit legacy installation (no catalog on either endpoint) runs the default bundle.
            if not all(absent) or saved_model is not None:
                raise ValueError("policy catalog missing on an endpoint; restore both catalogs or the legacy selection")
        else:
            model = installed[0].get("model")
            if model not in MODELS or installed[1].get("model") != model:
                raise ValueError("selected policy differs across HDU and MDU; select the same installed model")
            if saved_model is not None and saved_model != model:
                raise ValueError("saved policy differs from installed selections; select the intended model again")
            verified = [self.exchange(host, config, {"op": "verify_policy_model", "model": model})
                        for host in ("hdu", "mdu")]
            for key in ("model", "policy_sha256", "deploy_sha256"):
                if not verified[0].get(key) or verified[0].get(key) != verified[1].get(key):
                    raise ValueError("Runner and Planner policy bundles differ")
            for key in ("receive_only", "required_ball_model"):
                if verified[0].get(key) != verified[1].get(key):
                    raise ValueError(f"{model} bundle capabilities differ across endpoints")
            receive_only = verified[0].get("receive_only") is True
            required_ball_model = verified[0].get("required_ball_model")
            if model in PPQ004_MODELS and required_ball_model != "ppq004":
                raise ValueError(f"{model} requires PPQ004 bundle capabilities")
            if required_ball_model is not None and required_ball_model not in PROFILES:
                raise ValueError("policy bundle requires an unsupported ball model")
            if mode == "KERNEL" and (model in MOCAP_MODELS or receive_only):
                raise ValueError("this policy requires OptiTrack receive mode")
            if verified[0].get("serve_csv") != verified[1].get("serve_csv"):
                raise ValueError(f"{model} serve CSV differs across endpoints")
            matched_csv = verified[0].get("serve_csv")
            if matched_csv and (not isinstance(csv, dict) or csv.get("sha256") != matched_csv.get("sha256")):
                raise ValueError(f"{model} requires its matched {matched_csv['name']} serve CSV; use the policy default")
            if receive_only:
                csv = None  # the installed receive-only bundle never consumes a serve CSV
        if mode != "KERNEL":
            # Also verify an absent selection: an interrupted/uncertain write
            # must not leave an unnoticed one-sided physics override.
            verified = [self.exchange(host, config, {"op": "verify_ball_model", "model": ball_model})
                        for host in ("laptop", "hdu")]
            models = [result.get("configured_model") for result in verified]
            if models[0] is None or models[0] != models[1]:
                raise ValueError("Planner and packetizer configured ball models do not match")
            if required_ball_model and models[0] != required_ball_model:
                raise ValueError(f"{model} requires {required_ball_model.upper()} on Planner and packetizer")
        digest = "DEFAULT"
        if csv:
            # Recheck existence and bytes before changing any hardware state.
            result = self.exchange("mdu", config, {"op": "verify_csv", "sha256": csv["sha256"]})
            digest = result["sha256"]
        if model is not None:
            with self._lock:
                # Show the verified installed selection even after a state-file migration.
                self._data["policy_model"] = model
                self._data["csv"] = csv
        return mode, digest
