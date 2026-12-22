import sys
from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _load_world_config():
    config_path = Path(__file__).resolve().parent.parent / "config" / "hope_world_frame.yaml"
    with config_path.open("r", encoding="utf-8") as handle:
        return yaml.safe_load(handle)["hope_world"]


# scripts/ in the source (or symlink-installed) tree, lib/hope_bringup when installed.
for _scripts in (Path(__file__).resolve().parents[1] / "scripts",
                 Path(__file__).resolve().parents[3] / "lib" / "hope_bringup"):
    if (_scripts / "world_frame_selection.py").is_file():
        sys.path.insert(0, str(_scripts))
        break
from world_frame_selection import selected_world_frame  # noqa: E402
import world_frame_selection  # noqa: E402


def selected_world_receipt(config):
    """(calibrated, sha256) of the world the base-pose wire describes.

    hope keeps the venue receipt of hope_world_frame.yaml. A centre-origin
    selection is the operator's own confirmed statement about the stream and
    is content-addressed separately, never under the hope venue receipt.
    """
    world_frame = selected_world_frame()
    contract = config["contract"]
    if world_frame == "hope":
        return bool(contract.get("venue_calibrated", False)), str(contract.get("calibration_sha256", ""))
    table = config["table_m"]
    return True, world_frame_selection.world_frame_contract_sha256(
        world_frame, table["length"], table["width"])


def _static_tf(parent_frame, child_frame, xyz, rpy):
    return Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name=f"{child_frame}_static_tf".replace("/", "_"),
        arguments=[
            "--x", str(xyz[0]),
            "--y", str(xyz[1]),
            "--z", str(xyz[2]),
            "--roll", str(rpy[0]),
            "--pitch", str(rpy[1]),
            "--yaw", str(rpy[2]),
            "--frame-id", parent_frame,
            "--child-frame-id", child_frame,
        ],
    )


def _static_tf_quat(parent_frame, child_frame, xyz, quat_wxyz):
    return Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name=f"{child_frame}_static_tf".replace("/", "_"),
        arguments=[
            "--x", str(xyz[0]),
            "--y", str(xyz[1]),
            "--z", str(xyz[2]),
            "--qx", str(quat_wxyz[1]),
            "--qy", str(quat_wxyz[2]),
            "--qz", str(quat_wxyz[3]),
            "--qw", str(quat_wxyz[0]),
            "--frame-id", parent_frame,
            "--child-frame-id", child_frame,
        ],
    )


def _calibrated_marker_tf(frames, offsets, robot):
    entry = offsets[robot]
    if not bool(entry.get("calibrated", False)):
        return LogInfo(
            msg=(
                f"[hope_world] {robot.upper()} marker->base TF NOT published: "
                "calibration receipt is missing (fail closed)"
            )
        )
    receipt = str(entry.get("calibration_sha256", ""))
    if len(receipt) != 64 or any(c not in "0123456789abcdefABCDEF" for c in receipt):
        raise RuntimeError(
            f"{robot} calibrated=true requires a 64-hex calibration_sha256 receipt"
        )
    return _static_tf_quat(
        frames[f"{robot}_mocap"],
        frames[f"{robot}_base_link"],
        entry["xyz_m"],
        entry["quaternion_wxyz"],
    )


def generate_launch_description():
    config = _load_world_config()
    frames = config["frames"]
    landmarks = config["landmarks_m"]
    offsets = config["mocap_to_base_link"]
    world_calibrated, world_sha256 = selected_world_receipt(config)
    x_hit = config["planner"]["x_hit"]
    ucb_calibration_file = LaunchConfiguration("ucb_calibration_file")
    base_pose_output_topic = LaunchConfiguration("base_pose_output_topic")
    table_side = LaunchConfiguration("table_side")
    tracked_marker_frame = LaunchConfiguration("tracked_marker_frame")
    tracked_pose_topic = LaunchConfiguration("tracked_pose_topic")
    table_length_m = LaunchConfiguration("table_length_m")
    table_width_m = LaunchConfiguration("table_width_m")
    require_marker_identity = LaunchConfiguration("require_marker_identity")
    localization_source = LaunchConfiguration("localization_source")

    nodes = [
        _static_tf(frames["world"], frames["table_center"], landmarks["table_center"], [0.0, 0.0, 0.0]),
        _static_tf(frames["world"], frames["p1_half_center"], landmarks["p1_half_center"], [0.0, 0.0, 0.0]),
        _static_tf(frames["world"], frames["p2_half_center"], landmarks["p2_half_center"], [0.0, 0.0, 0.0]),
        _static_tf(frames["world"], frames["net_center"], landmarks["net_center"], [0.0, 0.0, 0.0]),
        _static_tf(frames["world"], frames["floor_origin"], landmarks["floor_origin"], [0.0, 0.0, 0.0]),
        _static_tf(frames["world"], frames["virtual_hit_plane"], [x_hit, 0.0, 0.0], [0.0, 0.0, 0.0]),
        # Do not publish UCB_P1 -> pelvis_link into the vendor TF tree: the vendor
        # stack already owns pelvis_link below odom.  The relay publishes the
        # independently composed world pose on /a3/mocap/pelvis_pose instead.
        _calibrated_marker_tf(frames, offsets, "p2"),
        # Independent high-rate transport for the native runner and planner.
        # It publishes explicit schema-2 valid=0 packets until BOTH the Motive
        # world frame and marker->pelvis receipts are present.
        Node(
            package="hope_bringup",
            executable="hope_base_pose_flat_relay",
            name="hope_base_pose_flat_relay",
            output="screen",
            parameters=[{
                "input_topic": tracked_pose_topic,
                "output_topic": base_pose_output_topic,
                "expected_input_frame": frames["world"],
                "expected_marker_frame": tracked_marker_frame,
                "pelvis_frame": "pelvis_link",
                "pelvis_pose_topic": "/a3/mocap/pelvis_pose",
                "calibration_file": ucb_calibration_file,
                "localization_source": localization_source,
                "require_marker_identity": ParameterValue(
                    require_marker_identity, value_type=bool
                ),
                "policy_z_offset": config["planner"]["policy_z_offset"],
                "world_frame_calibrated": world_calibrated,
                "world_frame_sha256": world_sha256,
                "table_side": table_side,
                "table_length_m": table_length_m,
                "table_width_m": table_width_m,
                # Production launches this relay next to NatNet on the laptop.
                # The input header is already mapped into that host's
                # disciplined ROS system-time epoch.
                "source_stamp_mode": "input_header",
            }],
        ),
    ]
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "ucb_calibration_file",
                default_value="calibration/ucb_robot_to_pelvis.json",
                description=(
                    "laptop-local approved selected-UCB -> pelvis_link receipt"
                ),
            ),
            DeclareLaunchArgument(
                "base_pose_output_topic",
                default_value="/a3/base_pose_flat",
                description="schema-2 base-pose output topic",
            ),
            DeclareLaunchArgument("localization_source", default_value="calibration"),
            DeclareLaunchArgument("table_side", default_value="P1"),
            DeclareLaunchArgument("tracked_marker_frame", default_value="UCB_P1"),
            DeclareLaunchArgument("tracked_pose_topic", default_value="/UCB_P1/pose"),
            DeclareLaunchArgument(
                "table_length_m", default_value=str(config["table_m"]["length"])
            ),
            DeclareLaunchArgument(
                "table_width_m", default_value=str(config["table_m"]["width"])
            ),
            DeclareLaunchArgument(
                "require_marker_identity",
                default_value="false",
                description=(
                    "Require the live OptiTrack rigid-body ID to match the "
                    "calibration receipt source before publishing valid base pose."
                ),
            ),
            *nodes,
        ]
    )
