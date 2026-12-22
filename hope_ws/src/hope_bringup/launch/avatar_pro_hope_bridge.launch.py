"""CMTracker VRPN -> selected pelvis ground truth + ball transport.

Import config/pants_profiles/a3_{v2,v4}_{P1,P2}_ground_truth.json first.
VRPN has no marker ModelDef: geometry cannot be verified over this protocol.
The base wire remains invalid until table-world coordinates are confirmed.
The receiver validates the selected catalog asset automatically. This launch never starts the robot Runner.
HOPE_LIFECYCLE_WORLD_FRAME=center_* (the Foxglove world-frame selection) declares a VRPN
world whose origin is the table-surface centre; the relay shifts it onto the canonical corner.
"""
import hashlib
import os
import sys
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import ExecutableInPackage, FindPackageShare


# scripts/ in the source (or symlink-installed) tree, lib/hope_bringup when installed.
for _scripts in (Path(__file__).resolve().parents[1] / "scripts",
                 Path(__file__).resolve().parents[3] / "lib" / "hope_bringup"):
    if (_scripts / "world_frame_selection.py").is_file():
        sys.path.insert(0, str(_scripts))
        break
from world_frame_selection import selected_world_frame  # noqa: E402
import world_frame_selection  # noqa: E402


def generate_launch_description():
    # Written by the stopped-only Foxglove ball selector; late override wins.
    ball_profile = Path.home() / ".config/hope-foxglove/ball_physics.json"
    mobile_schedule = [{"adaptive_policy_lead_s": 0.65, "adaptive_scheduling_x_hit": 0.08}] if os.environ.get("HOPE_PACKETIZER_PROFILE") == "model23700" else []
    if os.environ.get("HOPE_PACKETIZER_PROFILE") == "model54000":
        mobile_schedule = [{"adaptive_policy_lead_s": 0.65, "adaptive_scheduling_x_hit": 0.0}]
    feature_remappings = []
    # FT128 163000, FT158 221000 and FT166 196000 run FT48's packetizer and feature topics; only their saved feature masks are their own.
    ft48_profiles = {"model137000": "ft48-controls", "model163000": "ft128-controls", "model221000": "ft158-controls", "model196000": "ft166-controls", "model199000": "ft172-controls", "model205000": "ft200-controls", "model209000": "ft224-controls", "model213000": "ft211-controls"}
    if os.environ.get("HOPE_PACKETIZER_PROFILE") in ft48_profiles:
        feature_remappings = [
            ("/hope/planner/ft89_features" + suffix, "/hope/planner/ft48_features" + suffix)
            for suffix in ("", "/pre_net", "/stream", "/serve_spin", "/flight_spin", "/own_spin", "/bounce_prior", "/bounce_serve")
        ]
        mobile_schedule = [PathJoinSubstitution([FindPackageShare("hope_planner_cpp"), "config", "ft48_137000", "model21800_flight_packetizer.yaml"]), {"ft89_feature_state_file": str(Path.home() / ".local" / "share" / "hope-foxglove" / ft48_profiles[os.environ["HOPE_PACKETIZER_PROFILE"]] / "mask")}]
    if os.environ.get("HOPE_PACKETIZER_PROFILE") == "model159000":
        mobile_schedule = [PathJoinSubstitution([FindPackageShare("hope_planner_cpp"), "config", "ft89_159000", "model21800_flight_packetizer.yaml"]), {"ft89_feature_state_file": str(Path.home() / ".local" / "share" / "hope-foxglove" / "ft89-controls" / "mask")}]
    ball_overrides = [str(ball_profile)] if ball_profile.exists() else [
        PathJoinSubstitution([FindPackageShare("hope_planner_cpp"), "config",
                              "ball_physics_ppq004_20261020.yaml"])
    ]
    config = Path(__file__).resolve().parent.parent / "config/avatar_pro_vrpn.yaml"
    arg = LaunchConfiguration
    typed = lambda name, kind: ParameterValue(arg(name), value_type=kind)
    # A nominal contract ID, activated ONLY by world_frame_confirmed. Never
    # reuse the Motive +90-degree venue receipt for a different VRPN world.
    world_sha = hashlib.sha256(
        b"hope.vrpn.operator_confirmed.canonical_table_world.v1;X=P1_to_P2;Z=up;"
        b"table_bounds_x=0,2.74;y=-1.525,0;surface_z=0"
    ).hexdigest()
    world_frame = selected_world_frame()
    if world_frame != "hope":
        # A different confirmed world must never reuse the canonical-world ID.
        world_sha = world_frame_selection.world_frame_contract_sha256(world_frame)
    declarations = [
        ("port", "3883", "VRPN TCP/UDP port."),
        ("update_freq", "300.0", "VRPN polling frequency, Hz."),
        ("start_vrpn_client", "true", "Start the VRPN client."),
        ("start_world", "false", "Compatibility argument; legacy Motive world is not loaded."),
        ("start_base_pose", "true", "Start guarded schema-2 localization adapter."),
        ("debug_session_id", "", "Flight packet session ID when packetization is enabled."),
        ("ball_tracking_mode", "rigid_body", "rigid_body (Ball) or auto."),
        ("ball_object", "Ball", "Case-sensitive ball sender name."),
        ("position_scale", "0.001", "0.001 for millimetres; 1.0 for metres."),
        ("pants_profile", "v2", "v2 or v4; initial standalone selection."),
        ("table_side", "P1", "P1 or P2 pants asset; never rotates the world or specifies a table end."),
        ("follow_lifecycle_config", "true", "Follow Foxglove CONFIRM CONFIG; wait if unavailable."),
        ("world_frame_confirmed", "false", "Operator verified VRPN world matches canonical table surface frame."),
        ("start_flight_packetizer", arg("world_frame_confirmed"),
         "Enable Planner ball packets; defaults to world_frame_confirmed. Set false only for pose-only diagnostics."),
        ("base_pose_output_topic", "/a3/base_pose_laptop_flat", "HDU relay input; do not bypass HDU clock stamping."),
    ]
    actions = [DeclareLaunchArgument("server", description="Required VRPN server IP; managed runs derive it from lifecycle config.")]
    actions += [DeclareLaunchArgument(name, default_value=value, description=description)
                for name, value, description in declarations]
    actions += [
        Node(package="vrpn_mocap", executable="client_node", namespace="vrpn_mocap",
             name="client_node", output="screen", condition=IfCondition(arg("start_vrpn_client")),
             parameters=[{"server": arg("server"), "port": typed("port", int),
                          "frame_id": "world", "update_freq": typed("update_freq", float),
                          "multi_sensor": True}]),
        Node(package="hope_bringup", executable="avatar_pro_vrpn_relay",
             name="avatar_pro_vrpn_relay", output="screen", parameters=[str(config), {
                 "server": arg("server"), "port": typed("port", int),
                 "ball_tracking_mode": arg("ball_tracking_mode"), "ball_object": arg("ball_object"),
                 "position_scale": typed("position_scale", float), "pants_profile": arg("pants_profile"),
                 "table_side": arg("table_side"), "follow_lifecycle_config": typed("follow_lifecycle_config", bool),
                 "world_frame_selection": world_frame,
                 "debug_session_id": arg("debug_session_id"),
                 # Ball and robot share canonical world coordinates for either pants asset.
                 "poses_topic": "/poses/operator_raw",
                 "ball_point_topic": "/ball/operator_raw_point",
             }]),
        Node(package="hope_bringup", executable="hope_base_pose_flat_relay",
             name="hope_base_pose_flat_relay", output="screen", condition=IfCondition(arg("start_base_pose")),
             parameters=[{
                 "localization_source": "vrpn_ground_truth",
                 "world_frame_calibrated": typed("world_frame_confirmed", bool),
                 "world_frame_sha256": world_sha, "source_stamp_mode": "input_header",
                 "output_topic": arg("base_pose_output_topic"), "policy_z_offset": 0.76,
             }]),
        Node(package="hope_planner_cpp", executable="hope_ball_flight_packetizer",
             prefix=[ExecutableInPackage("with_flight_packet_qos.sh", package="hope_bringup"),
                     " /ball/flight_packet --"],
             remappings=feature_remappings,
             name="hope_ball_flight_packetizer", output="screen",
             condition=IfCondition(arg("start_flight_packetizer")), parameters=[
                 PathJoinSubstitution([FindPackageShare("hope_planner_cpp"), "config",
                                       "model21800_flight_packetizer.yaml"]),
                 *ball_overrides, *mobile_schedule,
                 {"session_id": arg("debug_session_id"), "flight_packet_topic": "/ball/flight_packet",
                  "input_pose_topic": "/poses/planner_full", "gated_pose_topic": "/poses",
                  "play_state_status_bind": os.environ.get("HOPE_BALL_STATUS_BIND", "127.0.0.1")},
             ]),
    ]
    return LaunchDescription(actions)
