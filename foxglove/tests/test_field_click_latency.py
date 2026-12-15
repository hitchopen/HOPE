"""An operator click must not wait for the periodic checks, and a late check must not undo it."""
import json
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "foxglove/a3"))
import hope_ball_models
from hope_field_operations import FieldOperations


def manager(tmp_path, exchange):
    return FieldOperations(tmp_path, exchange, recorder=Mock(status=lambda: {}))


def test_click_runs_while_a_periodic_check_is_still_waiting(tmp_path):
    pytest.importorskip("rclpy")
    from hope_lifecycle_core import LifecycleConfig
    from hope_lifecycle_supervisor import LifecycleModule
    from rclpy.parameter import Parameter
    release, waiting = threading.Event(), threading.Event()
    selected = {"hdu": "model196000", "mdu": "model196000"}

    def exchange(host, _config, request):
        op = request["op"]
        if op == "inspect_ball_model":
            waiting.set()
            assert release.wait(10)
            return {"configured_model": "ppq004", "runtime": "NOT_RUNNING"}
        if op == "list_policy_models":
            return {"models": {name: {"available": True, "policy_sha256": name, "deploy_sha256": name}
                               for name in ("model196000", "model205000")}}
        if op == "select_policy_model":
            selected[host] = request["model"]
        return {"model": selected[host], "policy_sha256": selected[host], "deploy_sha256": selected[host]}

    with ThreadPoolExecutor(1) as clicks, ThreadPoolExecutor(1) as checks:
        node = SimpleNamespace(
            _lock=threading.Lock(), _stopping=False, _closed=False, _busy=False, _field_busy=False,
            _field_refresh_running=False, _state="STOPPED", _config=LifecycleConfig(revision=1),
            _field=manager(tmp_path, exchange), _field_pool=clicks, _refresh_pool=checks,
            _assets_editable_locked=lambda: True)
        node._refresh_ball_models = lambda: LifecycleModule._refresh_ball_models(node)
        try:
            node._refresh_ball_models()
            assert waiting.wait(5)
            request = SimpleNamespace(parameters=[Parameter("request", value=json.dumps(
                {"op": "set_policy_model", "model": "model205000"})).to_parameter_msg()])
            started = time.monotonic()
            response = LifecycleModule._field_command(node, request, SimpleNamespace())
            assert response.results[0].successful, response.results[0].reason
            assert time.monotonic() - started < 2 and not release.is_set()
            assert selected == {"hdu": "model205000", "mdu": "model205000"}
        finally:
            release.set()


def test_check_that_overlapped_a_change_is_discarded(tmp_path):
    configured = {"laptop": "ppq002", "hdu": "ppq002"}
    release, read = threading.Event(), threading.Event()

    def exchange(host, _config, request):
        op = request["op"]
        if op == "select_ball_model":
            configured[host] = request["model"]
        elif op == "inspect_ball_model":
            answer = {"configured_model": configured[host], "runtime": "NOT_RUNNING"}
            if not read.is_set() and host == "hdu":
                read.set()
                assert release.wait(10)
            return answer
        return {"model": configured[host]}

    field = manager(tmp_path, exchange)
    old = threading.Thread(target=field.refresh_ball_models, args=(SimpleNamespace(),))
    old.start()
    assert read.wait(5)
    result = field.command({"op": "set_ball_model", "model": "ppq004"}, SimpleNamespace(), stopped=True)
    assert result["ball_model_status"]["configured_model"] == "ppq004"
    release.set()
    old.join(5)
    status = field.status()["ball_model_status"]
    assert (status["state"], status["configured_model"]) == ("CONFIGURED", "ppq004")


def test_both_boards_switch_at_the_same_time(tmp_path):
    together = threading.Barrier(2, timeout=5)

    def exchange(host, _config, request):
        if request["op"] == "list_policy_models":
            return {"models": {"model205000": {"available": True}}}
        together.wait()  # A sequential caller breaks the barrier.
        return {"model": "model205000", "policy_sha256": "a", "deploy_sha256": "b"}

    result = manager(tmp_path, exchange).command(
        {"op": "set_policy_model", "model": "model205000"}, SimpleNamespace(revision=1), stopped=True)
    assert result["policy_model"] == "model205000"


def test_failed_board_restores_the_other_one(tmp_path):
    selected = {"hdu": "model196000", "mdu": "model196000"}

    def exchange(host, _config, request):
        if request["op"] == "list_policy_models":
            return {"models": {"model205000": {"available": True}}}
        if request["op"] == "select_policy_model":
            if host == "hdu" and request["model"] == "model205000":
                raise ValueError("stop Runner and Planner before selecting policy")
            selected[host] = request["model"]
        return {"model": selected[host]}

    field = manager(tmp_path, exchange)
    with pytest.raises(ValueError, match="stop Runner and Planner"):
        field.command({"op": "set_policy_model", "model": "model205000"},
                      SimpleNamespace(revision=1), stopped=True)
    assert selected == {"hdu": "model196000", "mdu": "model196000"}
    assert field.status()["policy_model"] is None


def test_stopped_node_is_reported_without_starting_ros(tmp_path, monkeypatch):
    live = Mock(return_value={"k": 1})
    monkeypatch.setattr(hope_ball_models, "live_parameters", live)
    monkeypatch.setattr(hope_ball_models, "process_running", lambda _node: False)
    assert hope_ball_models.display_parameters("hope_planner", ["k"]) is None
    live.assert_not_called()
    monkeypatch.setattr(hope_ball_models, "process_running", lambda _node: True)
    assert hope_ball_models.display_parameters("hope_planner", ["k"]) == {"k": 1}


def test_process_lookup_matches_the_real_executable_only(tmp_path):
    for pid, argv in (("10", b"bash\0/opt/hope_planner_cpp_node\0"), ("11", b"\xff\xfe\0"), ("12", b"")):
        (tmp_path / pid).mkdir()
        (tmp_path / pid / "cmdline").write_bytes(argv)
    assert not hope_ball_models.process_running("hope_planner", tmp_path)
    (tmp_path / "13").mkdir()
    (tmp_path / "13/cmdline").write_bytes(b"/opt/x/hope_planner_cpp_node\0--ros-args\0")
    assert hope_ball_models.process_running("hope_planner", tmp_path)
    assert not hope_ball_models.process_running("hope_ball_flight_packetizer", tmp_path)


def test_start_verification_still_queries_the_live_graph():
    source = (ROOT / "foxglove/a3/hope_ball_models.py").read_text()
    assert 'display_parameters if request.get("op") == "inspect_ball_model" else live_parameters' in source
