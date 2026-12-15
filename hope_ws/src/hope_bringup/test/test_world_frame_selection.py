import importlib.util
import math
import sys
from pathlib import Path

import pytest
import yaml

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "scripts"))

from world_frame_selection import (  # noqa: E402
    WORLD_FRAMES,
    selected_world_frame,
    source_to_canonical,
    source_transform,
    world_frame_contract_sha256,
)
from vrpn_pants_contract import Selection, normalize_pose  # noqa: E402
from table_side_transform import AutomaticTableFrame  # noqa: E402

LENGTH, WIDTH = 2.74, 1.525
IDENTITY = (0.0, 0.0, 0.0, 1.0)
# Unit vector of the stream axis that points from the table centre to OUR robot.
TOWARD_US = {"center_xneg": (-1, 0), "center_xpos": (1, 0), "center_yneg": (0, -1), "center_ypos": (0, 1)}


def test_hope_adds_nothing():
    assert source_transform("hope") is None
    assert source_to_canonical("hope", (0.2, -0.4, 0.9), (0.1, 0.2, 0.3, 0.9)) == (
        (0.2, -0.4, 0.9), (0.1, 0.2, 0.3, 0.9))


@pytest.mark.parametrize("frame", sorted(TOWARD_US))
def test_centre_origin_lands_on_the_canonical_table(frame):
    ux, uy = TOWARD_US[frame]
    centre, _ = source_to_canonical(frame, (0.0, 0.0, 0.25), IDENTITY, LENGTH, WIDTH)
    assert centre == pytest.approx((LENGTH / 2, -WIDTH / 2, 0.25))
    # Our robot, 0.6 m behind its end line on the table centre line, facing the table.
    ours, _ = source_to_canonical(frame, (ux * 1.97, uy * 1.97, 0.3), IDENTITY, LENGTH, WIDTH)
    assert ours == pytest.approx((-0.6, -WIDTH / 2, 0.3))
    theirs, _ = source_to_canonical(frame, (-ux * 1.97, -uy * 1.97, 0.3), IDENTITY, LENGTH, WIDTH)
    assert theirs == pytest.approx((LENGTH + 0.6, -WIDTH / 2, 0.3))
    # A ball on our left table edge (canonical y = 0) seen from our end.
    left = (uy * WIDTH / 2, -ux * WIDTH / 2)  # z x (direction we face), facing = -toward_us
    left_edge, _ = source_to_canonical(frame, (left[0], left[1], 0.0), IDENTITY, LENGTH, WIDTH)
    assert left_edge == pytest.approx((LENGTH / 2, 0.0, 0.0))


@pytest.mark.parametrize("frame", sorted(TOWARD_US))
def test_robot_facing_the_table_faces_canonical_plus_x(frame):
    ux, uy = TOWARD_US[frame]
    heading = math.atan2(-uy, -ux)  # stream yaw of a robot looking at the table centre
    _, q = source_to_canonical(
        frame, (0.0, 0.0, 0.0), (0.0, 0.0, math.sin(heading / 2), math.cos(heading / 2)))
    assert abs(q[3]) == pytest.approx(1.0)
    assert q[:3] == pytest.approx((0.0, 0.0, 0.0), abs=1e-12)


@pytest.mark.parametrize("frame", sorted(TOWARD_US))
def test_relay_math_equals_the_natnet_driver_world_transform(frame):
    # WorldFrameTransform (world_frame_transform.hpp), fed the same yaw/translation.
    yaw_degrees, translation = source_transform(frame, LENGTH, WIDTH)
    yaw = math.radians(yaw_degrees)
    c, s, hc, hs = math.cos(yaw), math.sin(yaw), math.cos(yaw / 2), math.sin(yaw / 2)
    x, y, z = 0.31, -1.2, 0.47
    qx, qy, qz, qw = 0.1, -0.3, 0.5, 0.8
    position, quaternion = source_to_canonical(frame, (x, y, z), (qx, qy, qz, qw), LENGTH, WIDTH)
    assert position == pytest.approx(
        (c * x - s * y + translation[0], s * x + c * y + translation[1], z + translation[2]))
    assert quaternion == pytest.approx(
        (hc * qx - hs * qy, hs * qx + hc * qy, hc * qz + hs * qw, hc * qw - hs * qz))


def test_invalid_orientation_is_not_turned_into_a_rotation():
    _, quaternion = source_to_canonical("center_xpos", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0))
    assert quaternion == (0.0, 0.0, 0.0, 0.0)


@pytest.mark.parametrize("value", ["", "HOPE", "center", "center_zpos", "P1"])
def test_unknown_selection_fails_closed(value):
    with pytest.raises(ValueError, match="world_frame"):
        source_transform(value)
    with pytest.raises(ValueError, match="world_frame"):
        selected_world_frame({"HOPE_LIFECYCLE_WORLD_FRAME": value})


def test_environment_selection_defaults_to_hope():
    assert selected_world_frame({}) == "hope"
    assert selected_world_frame({"HOPE_LIFECYCLE_WORLD_FRAME": "center_yneg"}) == "center_yneg"


def test_each_centre_world_has_its_own_receipt():
    receipts = {world_frame_contract_sha256(frame) for frame in WORLD_FRAMES if frame != "hope"}
    assert len(receipts) == 4 and all(len(value) == 64 for value in receipts)
    assert world_frame_contract_sha256("center_xneg") == world_frame_contract_sha256("center_xneg", LENGTH, WIDTH)
    with pytest.raises(ValueError):
        world_frame_contract_sha256("hope")


def test_vrpn_centre_stream_in_millimetres_reaches_the_policy_frame():
    # Our robot on the +X side of a centre-origin stream, facing -X.
    position, quaternion = normalize_pose(
        (1970.0, 0.0, 300.0), (0.0, 0.0, 1.0, 0.0), 0.001, Selection(), world_frame="center_xpos")
    assert position == pytest.approx((-0.6, -WIDTH / 2, 0.3))
    assert abs(quaternion[3]) == pytest.approx(1.0)
    # The end latch sees canonical coordinates, so our own end is always P1.
    assert AutomaticTableFrame().observe(position) == "P1"
    with pytest.raises(ValueError):
        normalize_pose((math.nan, 0.0, 0.0), IDENTITY, 0.001, Selection(), world_frame="center_xpos")


def _launch(name):
    pytest.importorskip("launch")
    pytest.importorskip("launch_ros")
    spec = importlib.util.spec_from_file_location("world_frame_launch_test", PACKAGE / "launch" / name)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _world():
    return yaml.safe_load((PACKAGE / "config/hope_world_frame.yaml").read_text())["hope_world"]


def test_motive_driver_keeps_the_venue_transform_unless_a_centre_world_is_selected(monkeypatch):
    module, world = _launch("optitrack_hope_bridge.launch.py"), _world()
    monkeypatch.delenv("HOPE_LIFECYCLE_WORLD_FRAME", raising=False)
    assert module.selected_motive_transform(world) == world["motive_to_world"]
    monkeypatch.setenv("HOPE_LIFECYCLE_WORLD_FRAME", "hope")
    assert module.selected_motive_transform(world) == {"yaw_degrees": 90.0, "translation_m": [0.0, 0.0, 0.0]}
    monkeypatch.setenv("HOPE_LIFECYCLE_WORLD_FRAME", "center_xpos")
    assert module.selected_motive_transform(world) == {
        "yaw_degrees": 180.0, "translation_m": [1.37, -0.7625, 0.0]}
    monkeypatch.setenv("HOPE_LIFECYCLE_WORLD_FRAME", "table_center")
    with pytest.raises(ValueError, match="world_frame"):
        module.selected_motive_transform(world)


def test_base_pose_receipt_follows_the_selected_world(monkeypatch):
    module, world = _launch("hope_world.launch.py"), _world()
    monkeypatch.delenv("HOPE_LIFECYCLE_WORLD_FRAME", raising=False)
    assert module.selected_world_receipt(world) == (True, world["contract"]["calibration_sha256"])
    monkeypatch.setenv("HOPE_LIFECYCLE_WORLD_FRAME", "center_xneg")
    assert module.selected_world_receipt(world) == (True, world_frame_contract_sha256("center_xneg"))
    assert module.selected_world_receipt(world)[1] != world["contract"]["calibration_sha256"]
