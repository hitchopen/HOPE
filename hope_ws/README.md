# HOPE ROS 2 workspace

`hope_ws` contains the HOPE planners, the HOPE message contract, and
source-specific relays that convert external mocap data into the canonical
`/poses` interface. It builds independently from both raw motion-capture
drivers.

On a new Laptop, first create the Ubuntu 24.04/ROS 2 Jazzy `hope` environment
through [`docs/DISTROBOX_SETUP.md`](../docs/DISTROBOX_SETUP.md), then build
inside it:

```bash
distrobox enter hope
source /opt/ros/jazzy/setup.bash
cd "$HOME/workspace/HOPE/hope_ws"
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## What's inside

| Member | Role |
|--------|------|
| [`src/hope_planner_cpp`](src/hope_planner_cpp/README.md) | C++ flight packetizer on the Laptop and Planner on the HDU. The managed launches combine shared YAML with model-specific settings. Check `/planner/diagnostics` for applied values. |
| `src/hope_planner` | Retired Python reference source, excluded from colcon by `COLCON_IGNORE`; offline comparisons only. |
| `src/hope_msgs` | `RacketCommand` (position, velocity, normal, strike timing, outgoing ball velocity, validity/feasibility flags) — the field-by-field contract is [`docs/PLANNER_INTERFACE.md`](../docs/PLANNER_INTERFACE.md). |
| `src/hope_bringup` | Managed and standalone bridges, [table-frame contract](src/hope_bringup/config/hope_world_frame.yaml), preflight/probe scripts and optional calibration tools. |
| `calibration_receipts/` | World origin and legacy P1 marker-CAD receipts. Default live Motive localization uses the streamed definition. |

Bring-up documentation lives next to this file:
[`BRINGUP_TUTORIAL.md`](BRINGUP_TUTORIAL.md) (dry-run walkthrough),
[`SMOKE_TEST.md`](SMOKE_TEST.md) (no-hardware build/launch check), and
[`SHADOW_MODE.md`](SHADOW_MODE.md) (run against the real robot's state,
publish nothing).

## Managed field inputs

Use [Console Setup](../foxglove/extensions/hope-a3-console/README.md#mocap-setup) to confirm the source, world frame and player while stopped. Rebuild `hope_bringup` and `hope_planner_cpp` together and stage the matching Laptop helpers. The managed receiver starts the source-specific launch. Avoid starting a second standalone relay.

| Source | Managed launch | Robot identity and end |
| --- | --- | --- |
| Motive / NatNet | [optitrack_hope_bridge.launch.py](src/hope_bringup/launch/optitrack_hope_bridge.launch.py) | `robot_body_name` defaults to `UCB_A3` and maps to the selected `UCB_P1` or `UCB_P2`. Exact canonical names take precedence. P2 rotates ball and robot poses 180° about the table centre. |
| CMTracker / VRPN | [avatar_pro_hope_bridge.launch.py](src/hope_bringup/launch/avatar_pro_hope_bridge.launch.py) | The [relay](src/hope_bringup/scripts/avatar_pro_vrpn_relay) accepts `robot_object` (default `UCB_A3`). Choose the matching pants profile. The physical end is latched from the live pose. |

The Laptop passes `world_frame` through `HOPE_LIFECYCLE_WORLD_FRAME`. An absent selection means `hope` (venue Motive transform or confirmed canonical VRPN coordinates). For a Z-up origin at the table-surface centre, the [source transform](src/hope_bringup/scripts/world_frame_selection.py) first rotates about Z and then adds (1.37, −0.7625, 0) m. It replaces the venue transform and precedes end normalization.

| Selection | `center_xneg` | `center_ypos` | `center_xpos` | `center_yneg` |
| --- | --- | --- | --- | --- |
| Yaw | 0° | +90° | 180° | −90° |

For Motive, verify X < 0 for P1 or X > 2.74 m for P2 before end normalization. The Console starts table-centre mode at `center_xneg` and can offer a unique direction correction from the measured position. Confirm again after changing it. Check physical level separately. Neither the [frame mapping](../docs/interfaces/frames.md#selectable-source-frame-world_frame) nor the [Runner's IMU option](../a3_deploy/a3_deploy_example/README.md#pelvis-imu-tilt) corrects a tilted ball trajectory.

Both bridges feed `/poses/planner_full` to the Laptop packetizer. See [incoming ball prediction](src/hope_planner_cpp/README.md#incoming-ball-prediction) for profile selection, seven switches and persistence.

## OptiTrack input

For a standalone test, build and launch the sibling [NatNet adapter](../NatNet2ROS2/README.md) separately. The `optitrack_mct_relay` subscribes to `/optitrack/poses` (`motion_capture_tracking_interfaces/NamedPoseArray`) and publishes `/poses` and related topics. An empty array indicates that no configured asset was present. The relay emits no placeholder pose or TF.

The host running that relay needs local message type support. Source the
adapter workspace before the HOPE overlay:

```bash
source NatNet2ROS2/install/setup.bash
source hope_ws/install/setup.bash
ros2 launch hope_bringup hope_bringup.launch.py mocap_backend:=optitrack
```

See [`../NatNet2ROS2/README.md`](../NatNet2ROS2/README.md) and
[`../docs/OPTITRACK.md`](../docs/OPTITRACK.md) for the complete two-workspace
bringup.

## VRPN input

For a standalone ball-topic test, start the sibling `VRPN2ROS2` client independently, then launch the HOPE aggregator and planner. Replace the address placeholder before running.

```bash
# Terminal 1
source VRPN2ROS2/install/setup.bash
ros2 launch vrpn_mocap client.launch.yaml \
  server:="<CHINGMU_SERVER_IP>" port:=3883

# Terminal 2
source VRPN2ROS2/install/setup.bash
source hope_ws/install/setup.bash
ros2 launch hope_bringup hope_bringup.launch.py \
  mocap_backend:=vrpn \
  ball_pose_topic:=/vrpn_mocap/Ball/pose_id_0
```

`pose_to_posearray` preserves the incoming `PoseStamped` header. See
[`../VRPN2ROS2/README.md`](../VRPN2ROS2/README.md) for the strict source-time
and NTP epoch requirements. VRPN2ROS2 validates every source report and caps
each raw ROS output topic/sensor at 200 Hz by default. The C++ packetizer uses
the time-based `flight_window_s` setting (0.18 s by default), so changing the
ROS output rate does not require converting a sample-count window.
