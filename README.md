# HOPE: Hitch Open Ping-Pong Embodied AI Challenge

For a new field computer or A3 robot, start with the [现场装机与验收清单 / field setup checklist](docs/operations/field_setup_checklist.md). It covers Linux capture, an independent Apple Silicon Mac, HDU and MDU installation, daily preflight and a three-machine recording check. The Mac desktop and its bridged Ubuntu guest have separate setup steps. [Mac field operator guide](docs/operations/mac_field_operator.md)

The field release includes [Foxglove Console `2.2.0-beta.10.field.49`](foxglove/extensions/hope-a3-console/CHANGELOG.md), the [three-view layout](foxglove/layouts/field_three_view.json) and the [Live 3D layout](foxglove/layouts/console_3d.json). The [model catalog](a3_deploy/a3_deploy_example/models/README.md) ships four receive-only PPQ004 bundles.

| Start here | What to use |
| --- | --- |
| First installation | **FT48 137000** is the default. Follow [A3 deployment](#a3-deployment). |
| Newer receive policy | **FT166 196000** includes a launcher with optional pelvis IMU tilt. [English guide](hope_training/supermimic_hope/docs/FT166_196000_EN.md) · [中文指南](hope_training/supermimic_hope/docs/FT166_196000_ZH.md) |
| Train or resume | [SuperMimic](hope_training/supermimic_hope/README.md) includes FT48 and FT166 checkpoints, recipes and Gate3 instructions. Use Git LFS for training data and checkpoints. The deployment ONNX files are in regular Git. |
| Run the field Console | [Setup and controls](foxglove/extensions/hope-a3-console/README.md) covers source frames, body tilt, incoming-ball prediction and recording. |

**Operator link loss.** The native Runner in this tree monitors mocap progress during normal play. Its entry point does not enable a stop on Console or operator-relay heartbeat loss. Do not rely on disconnecting Foxglove to stop motion. See [Runner behavior](a3_deploy/a3_deploy_example/README.md#base-pose-freshness-and-operator-links).

A3 operations: [ELink startup checks and runtime diagnostics](docs/operations/foxglove_lifecycle.md#elink-startup-checks-and-runtime-diagnostics)
detect startup process/IPC and log failures without adding telemetry, battery or
clock-based motion gates. Normal Stand, Serve and Rally retain the existing
Runner/vendor protections. Clock correction uses the explicit, stopped
[Time Calibration workflow](docs/operations/foxglove_lifecycle.md#pre-operation-clock-correction).
The START background-cleanup step stops only the selected HDU camera app,
preserving vendor startup/audio, handheld-related services and the status/IP
display. Earlier HOPE shutdown of those dependencies was application-side
policy, not a vendor crash. See [handheld preservation and existing-robot
recovery](docs/operations/robot_runtime_policy.md#vendor-handheld-and-status-display)
for deployment checks and the remaining E-stop-continuity limitations during
HAL handover and clock maintenance.
The [required live qualification](docs/operations/robot_runtime_policy.md#required-live-validation-before-deployment)
includes a supported START → STOP cycle and clock-service restore, checking for
automatic vendor `Manual`/joint-control activation. Until handheld E-stop is
qualified during HOPE play, credit only a verified wired E-stop in HOPE sessions.
Follow the matched-component installation and hardware validation requirements
in those guides before deployment.
The local [native operations port](foxglove/a3/native/README.md) moves ROS sensor
processing, observer output and fixed Runner dispatch/ACK tracking to C++ while
retaining Python hardware orchestration. It isolates diagnostic traffic, adds
explicit same-boot session recovery and exposes latency/queue metrics. Its guide
covers parity tests, CPU measurement and attended deployment qualification.

For [shared ball physics](docs/operations/ball_physics_calibration.md), [mocap configuration](mocap/README.md) and [pelvis marker installation](agibot/mocap_sticker_shell_v3/README.md), use the component guides. The [model17400 staging example](docs/operations/deploy_and_gate3.md#model17400-pr87-runtime-alignment) and [model14600 Gate3 run](docs/gates/model14600_gate3_30balls_20261013.md) document earlier releases.

HOPE is an open platform for humanoid robot table tennis, developed by [Hitch Interactive](https://hitchinteractive.com) (Intelligent Racing Inc.) in collaboration with the [ROAR Platform](https://roar.berkeley.edu) at UC Berkeley. The challenge invites teams to deploy whole-body humanoid controllers that can rally a ping-pong ball against human opponents or other robots, using off-the-shelf humanoid hardware and an open-source perception and planning stack.

**New installations use Agibot A3 system v3.2.17 with SuperMimic 1.0 FT48-137000 and PPQ004.**
Start with the [deployment steps below](#a3-deployment) or open the [field setup checklist / 现场装机与验收清单](docs/operations/field_setup_checklist.md).

The repository includes SuperMimic and Isaac Lab training, a spin-aware ROS 2 Planner, MuJoCo/AimRT simulation with a ball model, and the native C++ A3 Runner. It also includes the challenge rulebooks and A3 mounting hardware. [A3 assets and hardware](agibot/README.md)

## A3 deployment

The steps below use the [FT48 release manifest](a3_deploy/a3_deploy_example/models/foxglove_policies/model137000/manifest.json). For FT166, use the [FT166 deployment instructions](hope_training/supermimic_hope/docs/FT166_196000_EN.md#2-deployment) throughout, including both catalogs, the matched Planner profile and the model-specific launcher.

1. **Install the operator computer.** Use Ubuntu 24.04 with ROS 2 Jazzy. On Apple Silicon, run Foxglove Desktop on macOS and use a wired-bridged ARM64 Ubuntu 24.04 guest with its own LAN address for ROS 2 and mocap. [Field computer setup](docs/operations/field_setup_checklist.md#电脑首次安装) · [Mac field operator guide](docs/operations/mac_field_operator.md)
2. **Install the matched robot packages.** Build the Rockchip ARM64 Runner for the target BSP and install it on the MDU alongside the FT48 bundle. Install the matching Planner profile and native operations services on the HDU, and the matching FT48 packetizer on the operator computer. Initialize `model137000` explicitly on both boards. With HOPE `STOPPED`, select **FT48 137000 · Receive only** and **PPQ004** in Foxglove, then verify both board selections and the policy and deploy hashes. [Robot installation and FT48 selection](docs/operations/field_setup_checklist.md#机器人首次安装)
3. **Commission the venue connection.** Confirm the network, gripper, firmware, mocap source and [source coordinate frame](docs/interfaces/frames.md#selectable-source-frame-world_frame) while stopped. Select the HOPE corner or table-centre origin to match the incoming stream. With Motive, P1/P2 selects the physical end. With VRPN, it selects the pants asset and the live pose determines the end. Resolve any position warning before START. [ELink preflight](docs/operations/field_setup_checklist.md#a3-系统与-elink-预检)
4. **Choose body tilt if available.** With the FT166 field launcher, use **Setup → Body tilt → Pelvis IMU** (配置 → 身体倾角 → 骨盆 IMU) while stopped. The choice is saved per model for the next START. Mocap is the default. IMU mode takes policy roll and pitch from the pelvis IMU and retains mocap heading and position. Verify mounting and frame alignment first. [Activation, checks and limitations](foxglove/extensions/hope-a3-console/README.md#body-tilt)

START leaves the Runner in `PASSIVE`. Confirm the actual Runner and Planner identities before the attended Stand → Receive workflow. The required live checks cover a supported START → STOP cycle and clock-service restoration. Use a verified wired E-stop during HOPE sessions until the handheld E-stop is qualified through HAL handover. [Live qualification](docs/operations/robot_runtime_policy.md#required-live-validation-before-deployment) · [Vendor startup and handheld](docs/operations/robot_runtime_policy.md#vendor-handheld-and-status-display) · [Time Calibration](docs/operations/foxglove_lifecycle.md#pre-operation-clock-correction)

During normal play, the operator computer classifies flight after coordinate conversion and forwards qualified opponent serves and rallies. Pelvis messages bypass the ball gate. The Runner marks an optical pose held after 20 ms and uses a 750 ms rescue limit for loss of real updates. [Runner timing](a3_deploy/a3_deploy_example/README.md#base-pose-freshness-and-operator-links) · [Ball states and Console pairing](docs/operations/laptop_ball_states.md)

For service installation, rollback and testing, see the [native operations guide](foxglove/a3/native/README.md), [HDU monitor](foxglove/README.md#native-monitor-migration-and-verification) and [mocap configuration relay](foxglove/README.md#native-mocap-configuration-transport). The SuperMimic 1.0 guide covers FT48 tuning, training and Gate3 simulation. [English](hope_training/supermimic_hope/docs/SUPERMIMIC_V1.0_EN.md) · [中文](hope_training/supermimic_hope/docs/SUPERMIMIC_V1.0_ZH.md)

The H3002 right hand has two body options with a shared cap. The integrated
wrist and hand mounts to the A3 metal collar. The hand-only body mounts to the
original 45-degree flange. [H3002 right hand](agibot/right_wrist_hand_unified/README.md) ·
[Right wrist paddle flange](agibot/right_wrist_paddle_flange/README.md)

The v3 pelvis marker shell guide includes the printable halves and marker
transforms to `pelvis_link`. [V3 pelvis marker shell](agibot/mocap_sticker_shell_v3/README.md)

## How To Read This Repository

For field acquisition and robot commissioning, use the [field setup checklist](docs/operations/field_setup_checklist.md). For a training or build workstation, use the [environment guide](docs/DISTROBOX_SETUP.md).
For training, choose the [FT48 and FT166 recipes](hope_training/supermimic_hope/README.md) or the [Isaac Lab quickstart](QUICKSTART_A3_ISAAC.md).
The rest of the repository is organized into four layers:

| Layer | What to read or run | Purpose |
|-------|---------------------|---------|
| Training and export | `hope_training/supermimic_hope/`, `QUICKSTART_A3_ISAAC.md`, `hope_training/whole_body_tracking/` | Train or evaluate SuperMimic in MuJoCo-Warp, or train and export a separate whole-body policy with Isaac Lab. |
| Stable public contracts | `A3_ASSETS.md`, `docs/interfaces/`, `docs/POLICY_INTERFACE.md`, `docs/PLANNER_INTERFACE.md` | Frame conventions, joint order, the 110-D `hitter_pure` observation / 31-D action policy IO, ROS topics incl. the schema-tagged flat wire, `RacketCommand`, and asset expectations that stay stable when you integrate your own code. |
| Deploy and simulation references | `apps/a3_mujoco_serve/`, `a3_deploy/`, `agibot/`, `docs/RUN_ON_AGIBOT.md` | The self-contained deterministic MuJoCo → DLS IK → CSV → high-level A3 serve app; the native C++ deploy runner with its gate/rehearsal scripts (`a3_deploy/a3_deploy_example/`) and the MuJoCo/AimRT simulation fork with the real ball plant (`a3_deploy/A3_MuJoCo_Sim/`); and Agibot-provided A3 materials. |
| Background material | `NatNet2ROS2/`, `VRPN2ROS2/`, `hope_ws/`, `mocap/`, root `HOPE_*_Reference_Setup.md`, `REFERENCE_DOCS.md`, `ROADMAP.md` | The independent raw-mocap adapters and HOPE ROS 2 workspace with the C++ packetizer and Planner for arena integration, the mocap frame/topic docs, the preserved design documents, and current scope/direction. |

## Reproduce the working environment on a new machine

For the released receive policies, start with the [SuperMimic training environment](hope_training/supermimic_hope/docs/SUPERMIMIC_V1.0_EN.md#31-environment). The [workstation setup](docs/DISTROBOX_SETUP.md) also covers two isolated environments for Isaac Lab and ROS 2.

- `grasping`: a digest-pinned NVIDIA Distrobox with Isaac Sim 5.1.0, Python
  3.11, Isaac Lab 0.54.2, PyTorch 2.7.0+cu128 and `rsl_rl` 3.1.2;
- `hope`: Ubuntu 24.04 with ROS 2 Jazzy and the native C++/MuJoCo build
  dependencies.

Do not replace individual packages with their latest releases during initial
setup. First reproduce the pinned environment and pass its CUDA/import/asset
smoke; treat a later Isaac or PyTorch upgrade as a separate migration.

## Train and export with Isaac Lab

This is the separate Isaac Lab workflow. For the FT48 and FT166 weights and their MuJoCo-Warp training recipes, use [SuperMimic](hope_training/supermimic_hope/README.md).

```bash
# 1. Prepare the A3 Isaac asset (bundled racket-equipped URDF)
distrobox enter grasping
if [[ -n "${CONDA_PREFIX:-}" ]]; then conda deactivate; fi
cd "$HOME/workspace/HOPE/hope_training/whole_body_tracking"
source setup_train_env.sh
hope_isaac_py scripts/prepare_a3_isaac_asset.py --force

# 2. Train a rally policy (inside the pinned Isaac environment).
#    The complete validated forehand/backhand reference pair is included.
hope_isaac_py scripts/train.py task=HOPEPingPong algo=ppo headless=true \
    motion_file=../motions/preprocessed/hope_forehand.npz \
    motion_file_2=../motions/preprocessed/hope_backhand.npz

# 3. Set these to the run directory and checkpoint created by training.
run_dir="logs/rsl_rl/agibot_a3_hitter_pingpong/<run>"
checkpoint="$run_dir/model_<iter>.pt"
hope_isaac_py scripts/evaluate.py --checkpoint "$checkpoint"

# 4. Export the actor, then evaluate it in MuJoCo.
hope_isaac_py scripts/export_onnx.py --checkpoint "$checkpoint"
python3 scripts/mujoco_eval_onnx.py --onnx "$run_dir/exported/policy.onnx"
```

For a standalone ROS 2 smoke test, start from the repository root in the `hope` environment. See the [workspace build steps](hope_ws/README.md) and [smoke-test guide](hope_ws/SMOKE_TEST.md).

```bash
source /opt/ros/jazzy/setup.bash
cd hope_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch hope_bringup hope_bringup.launch.py use_fake_ball:=true
```

The [Python reference harness](a3_deploy/a3_deploy_example/reference/README.md) can run its own example feed or consume legacy schema 1/2 commands. The native field Planner uses schema 4 with shared HOME. For closed-loop evaluation of a field policy, follow the matched [FT48](hope_training/supermimic_hope/docs/SUPERMIMIC_V1.0_EN.md) or [FT166 Gate3 instructions](hope_training/supermimic_hope/docs/FT166_196000_EN.md#5-gate3-tests). For the separate Isaac evaluation path see [TRAIN_POLICY.md](docs/TRAIN_POLICY.md#evaluation) and [RUN_ON_AGIBOT.md](docs/RUN_ON_AGIBOT.md).

The complete validated reference pair is included under the stable public names
`hope_training/motions/preprocessed/hope_forehand.npz` and `hope_backhand.npz`.
Use [docs/REPLACE_MOTIONS.md](docs/REPLACE_MOTIONS.md) only to substitute your own
retargeted motions. See [QUICKSTART_A3_ISAAC.md](QUICKSTART_A3_ISAAC.md) for the full
install → train → export → evaluate → run loop, and
[docs/RUN_ON_AGIBOT.md](docs/RUN_ON_AGIBOT.md) for the deploy path.

## ROS 2 motion-capture adapters and shared NTP time

HOPE provides two independently built ROS 2 motion-capture adapters:
[NatNet2ROS2](NatNet2ROS2/README.md#ros-2-ntp-timestamp-estimation) for
OptiTrack Motive/NatNet and
[VRPN2ROS2](VRPN2ROS2/README.md#ros-2-ntp-timestamp-estimation-and-validation)
for Chingmu CMTracker/MCServer. Both paths express every accepted ROS 2 header
timestamp in the adapter host computer's NTP-disciplined
`RCL_SYSTEM_TIME`/Unix epoch. Here “world clock” means absolute UTC/Unix wall
clock, not the ROS `world` coordinate frame.

The OptiTrack competition baseline is **MotiveBody 3.5.0.1 Beta 1 with native
NatNet 4.5 multicast**: command port `1510`, data port `1511`, and multicast
group `239.255.42.99`. Set NatNet2ROS2 `hostname` to the Motive server's
venue-network IPv4 address and `interface_ip` to the adapter computer's own
wired-NIC IPv4 address on that network.
Because multicast always carries Motive's native bitstream, the adapter's
bounded NatNet 4.1+ decoder skips the additive 4.5 IMU/GPIO sections safely
instead of requesting an older stream version. The venue preflight reports
MotiveBody/NatNet version differences as warnings rather than rejecting a
working patch or beta revision; multicast settings, competition assets, clock
mapping, live decoding, and native frame rate remain blocking checks. See the
[OptiTrack bring-up guide](docs/OPTITRACK.md) and
[NatNet2ROS2 details](NatNet2ROS2/README.md).

In standalone mode both adapters validate source reports before applying a
configurable ROS 2 output-rate cap, reducing DDS traffic without changing the
selected report's source timestamp. Set `output_rate_hz:=0.0` to publish
every accepted report.

| Adapter | Default ROS 2 output cap | Downsampled output |
|---|---:|---|
| **NatNet2ROS2** | **200 Hz** | The standalone default filters `/optitrack/poses` to available `Ball`, `P1` and `P2` entries. An empty array means the source is live with no matching body. The [managed bridge](hope_ws/README.md#managed-field-inputs) supplies its own filters and aliases. |
| **VRPN2ROS2** | **200 Hz** | Each pose, velocity, and acceleration topic independently, per tracker sensor |

| Adapter | Source timestamp | Conversion into the adapter host world clock | Trust requirement |
|---|---|---|---|
| **NatNet2ROS2** | Motive `CameraMidExposureTimestamp` in the Motive QPC domain | NatNet echo exchanges estimate the QPC-to-adapter-steady-clock mapping; the measured capture age is subtracted from the adapter's Chrony-disciplined `RCL_SYSTEM_TIME`. Motive's Windows wall clock is not used for this conversion. The filtered ROS pose array is capped at 200 Hz by default (`output_rate_hz` is configurable). | Mapping age and uncertainty must pass the configured gates. |
| **VRPN2ROS2** | CMTracker/MCServer report `timeval` | The source seconds/microseconds are decoded as Unix time and validated against the adapter's Chrony-disciplined `RCL_SYSTEM_TIME`; absolute-age and sliding minimum-age gates detect invalid or changed timing regimes. Raw ROS outputs are capped at 200 Hz per topic/sensor by default. | The VRPN server host must already share the same NTP epoch; VRPN itself does not synchronize clocks. |

The adapter computer and the humanoid robot computer **must be synchronized to
the same approved NTP server or equivalent common time source before live
mocap control**. Matching ROS message types or plausible-looking timestamps is
not evidence of synchronization. For the VRPN path, the CMTracker/MCServer host
must also be NTP-disciplined because its wall-clock `timeval` is carried on the
wire. NatNet's QPC mapping avoids depending on the Motive Windows wall clock,
but the adapter host and robot must still share UTC so the resulting ROS stamp
can be compared with robot state and future execution time.

For the A3 clock chain and installation runbook, see
[agibot/README.md](agibot/README.md#clock-synchronization).
Internet/NTP loss does not block ordinary offline A3 applications, but the
robot is not qualified for external-mocap strike timing until both the adapter
and A3 clock-health gates pass. Clock drift or mixed domains can corrupt state
estimation, latency measurement, recording, calibration, and strike timing
even while ROS 2 topics appear healthy.

## A3 shell v3: P1/P2 sticker installation and pelvis alignment

Use **one unchanged 17-station v3 printable design** for both players, but
apply **12 round 12 mm reflective stickers per robot** in two different
patterns. The shell halves, mounting holes and CAD transform tables are
unchanged; this update changes which stations are reflective, not the hardware.

| Player | Install reflective stickers at these 12 stations | Leave these five stations nonreflective | Front / rear |
|---|---|---|---|
| P1 | S19, S20, S11, S12, S22, S21, S13, S14, S04, S05, S16, S18 | S06, S07, S08, S15, S17 | 7 / 5 |
| P2 | S04, S05, S06, S07, S08, S11, S12, S15, S17, S18, S20, S22 | S13, S14, S16, S19, S21 | 4 / 8 |

Use the original Sxx station labels; do not renumber the shell. Centre each
sticker on its flat seat, with **0.20 mm total film-plus-adhesive thickness**.
Keep unused stations nonreflective under the cameras' IR illumination.
These assets describe sticker surfaces, not marker-ball centres.

Import the matching player file for the selected mocap vendor. **P1 and P2
each define 12 markers in both formats; neither is the full 17-marker set.**

| Player | OptiTrack / Motive | ChingMu / CMTracker |
|---|---|---|
| P1 / `UCB_P1` | [P1.motive](agibot/mocap_sticker_shell_v3/motive_asset/P1.motive) | [P1.json](agibot/mocap_sticker_shell_v3/vrpn_asset/P1.json) |
| P2 / `UCB_P2` | [P2.motive](agibot/mocap_sticker_shell_v3/motive_asset/P2.motive) | [P2.json](agibot/mocap_sticker_shell_v3/vrpn_asset/P2.json) |

These are import names. Managed receivers also accept `UCB_A3`. Motive maps that name to the selected physical end. VRPN selects the pants asset and determines the physical end from the pose. Keep the marker layout matched to the installed shell.

Both pairs use the same nominal CAD sticker centres and **pelvis_link** origin,
with ROS **X forward, Y left, Z up**. The intended fixed body-to-pelvis transform
is identity; do not recenter or rotate the P2 local pattern. Motive stores native
Y-up metres and requires Streaming **Up Axis = Z Up** plus the existing
MODELDEF basis conversion. ChingMu stores ROS-axis millimetres directly.
See the [Motive import guide](agibot/mocap_sticker_shell_v3/motive_asset/README.md)
and [ChingMu import guide](agibot/mocap_sticker_shell_v3/vrpn_asset/README.md).

The [installation PDF](agibot/mocap_sticker_shell_v3/output/pdf/A3_marker_shell_v3_instructions.pdf)
shows front/rear placement and a walk-around map. The seven shared stations are
**S04, S05, S11, S12, S18, S20, S22**; shared-only views can still be ambiguous,
and all five P2-only stations are on the rear. The CAD folder is v3; ChingMu's runtime selector is **V4**
with side-specific profiles. Native import/re-export, physical pelvis alignment,
world/table registration and simultaneous two-body occlusion tests remain required.

The two vendor import folders contain only the current P1/P2 pair, manifest
and README. Obsolete all-17 player helpers have been removed; original
measurements and historical regression fixtures are kept outside these folders
and must not be imported for the current installation.

Default `motive_live` still accepts the selected live definition without a file
pin or calibration JSON. Optional `motive_asset` now checks the correct player's
12-marker reference. The older measured `stickers_v3` calibration tool requires
all 17 markers and **does not support these 12-marker installations**; do not
reuse its receipts. See [calibration limits](calibration/README.md) and the
[VRPN operator guide](docs/operations/vrpn_pants_profiles.md).

### Shared 18-marker ping-pong ball

ChingMu and OptiTrack share one asymmetric layout of eighteen 6 mm stickers
on a 40 mm ball. Print the shared two-piece jig and import the `Ball` asset for
your tracking software. The package includes the STL, CMTracker JSON, native
Motive and CSV assets, and a layout preview. See the [printing and import guide](mocap/README.md#shared-18-sticker-ping-pong-ball-jig-and-assets).

## Database

Open-source datasets for HOPE and humanoid robot table-tennis research:

1. [HOPE-2026-Beijing (ModelScope)](https://www.modelscope.cn/datasets/hitchopen/HOPE-2026-Beijing/files) — Beijing robot table-tennis motion-capture recordings in CSV and FBX formats.
2. [PPQ004 three-star ball dataset](calibration/ppq004_20261020/README.md) — three raw C3D recordings, complete trajectory CSVs and extracted NPZ data, with checksums and archived fit results.

For the recorded ball/table setup, the [calculated flight and bounce coefficients](hope_ws/src/hope_planner_cpp/config/ball_physics_ppq004_20261020.yaml)
are provided alongside the [Python fitting pipeline](calibration/ppq004_20261020/tools/refit_ppq_multibounce.py),
which uses SciPy and a C++ RK4 kernel. See the [reproduction instructions](calibration/ppq004_20261020/REPRODUCE.md)
for dependencies and commands.

## Preserved Reference Documents

| Document | Description | Version |
|----------|-------------|---------|
| [Motion Capture System Reference Setup](mocap/HOPE_Motion_Capture_System_and_Coordinates_Reference_Setup.md) | OptiTrack/NatNet and Chingmu/VRPN ROS 2 arena configuration, coordinate frames, competition rigid bodies (`Ball`, `P1`, `P2`; `Table` for calibration only), robot root-frame registration, and streaming pipelines | v0.7 |
| [7DOF Racket Model-based Planner Reference Setup](HOPE_7DOF_Racket_Model_based_Planner_Reference_Setup.md) | Ball state estimation, trajectory prediction, and racket target planning (Stages 1–3 of the HITTER framework), reimplemented in the HOPE canonical frame | v0.1 |
| [WBC Simulation Training Reference Setup](HOPE_WBC_Simulation_Training_Reference_Setup.md) | SMPL-X motion acquisition, GMR retargeting, BeyondMimic RL training pipeline for whole-body control (Stage 4), with dual-backend support for Isaac Lab and mjlab | v0.5 |
| [Hardware Deployment Reference Setup](HOPE_Hardware_Deployment_Reference_Setup.md) | Platform-specific real-robot deployment paths (including `legged_control2` and AimRT): ONNX inference, ROS 2 node graph, PD gain tuning, safety procedures, and competition workflow | v0.2 |

The three documents at the repository root each contain a **Section 0 prologue**
listing implementation differences from the original HITTER work (see
References); the mocap pair documents its differences inline. Where a preserved
document disagrees with the shipped code, the code and the `docs/` contracts win —
[REFERENCE_DOCS.md](REFERENCE_DOCS.md) is the index.

The competition rulebooks ship at the repository root:
[HOPE_AI_Challenge_2026_Rules_EN.docx](HOPE_AI_Challenge_2026_Rules_EN.docx) (English) and
[HOPE_AI_Challenge_2026_Rules_ZH.docx](HOPE_AI_Challenge_2026_Rules_ZH.docx) (中文).
Both specify a professional three-star 40+ plastic table-tennis ball for official
matches and the exhibition match (§2(8)).

## Folder Map

| Path | Purpose |
|------|---------|
| [README.md](README.md) | Repository orientation and the shortest train → export → evaluate → run commands. New teams should start here. |
| [QUICKSTART_A3_ISAAC.md](QUICKSTART_A3_ISAAC.md) | Step-by-step fresh-clone A3/Isaac setup. |
| `docs/` | Task guides ([TRAIN_POLICY](docs/TRAIN_POLICY.md), [REPLACE_MOTIONS](docs/REPLACE_MOTIONS.md), [RUN_ON_AGIBOT](docs/RUN_ON_AGIBOT.md), [OPTITRACK](docs/OPTITRACK.md), [EXTENDING_HOPE_PINGPONG](docs/EXTENDING_HOPE_PINGPONG.md), [REMOVED_FROM_STARTER](docs/REMOVED_FROM_STARTER.md)) and the public contracts ([POLICY_INTERFACE](docs/POLICY_INTERFACE.md), [PLANNER_INTERFACE](docs/PLANNER_INTERFACE.md), `docs/interfaces/`). |
| [A3_ASSETS.md](A3_ASSETS.md) | Asset map for the racket-equipped A3 URDF, the generated Isaac copy, joint order, and the Agibot-provided A3 reference materials. |
| [REFERENCE_DOCS.md](REFERENCE_DOCS.md) | Index of preserved architecture, rules, mocap, training, and deployment reference documents. |
| [ROADMAP.md](ROADMAP.md) | What is shipped, what is out of scope by design, and what comes next. |
| `HOPE_*_Reference_Setup.md` | Preserved system design documents (planner / WBC training / hardware deployment). |
| `HOPE_AI_Challenge_2026_Rules_EN.docx`, `..._ZH.docx` | Challenge rulebooks (English / 中文). |
| `configs/` | [Generic ball model](configs/ball_physics.yaml), [venue fit](configs/ball_physics_venue.yaml) and [incoming serve envelope](configs/incoming_ball_venue.yaml). For current field profiles see [Planner configuration](hope_ws/src/hope_planner_cpp/README.md). |
| `hope_training/` | [SuperMimic checkpoints and training](hope_training/supermimic_hope/README.md), [Isaac Lab extension](hope_training/whole_body_tracking/README.md), [reference motions](hope_training/motions/README.md), A3 joint order and [ball fitting tools](hope_training/ball_physics_fit/README.md). |
| `NatNet2ROS2/` | Independent ROS 2 workspace for the OptiTrack/MotiveBody NatNet 4.5 multicast adapter, named-pose interfaces, acquisition-time mapping, and driver tests. Build and launch it separately from `hope_ws`. |
| `VRPN2ROS2/` | Independent ROS 2 workspace for the ChingMu/VRPN client, strict server-time/NTP validation, and raw per-tracker `PoseStamped` topics. |
| `hope_ws/` | ROS 2 workspace: `hope_planner_cpp` (the supported C++ packetizer/Planner runtime), `hope_bringup` (relays, world-frame publisher, calibration tools, time-sync configs, fake publishers), `hope_msgs` (wire messages), and `calibration_receipts/` (venue calibration evidence). The retired Python Planner source is excluded from colcon and retained only for offline comparison. Raw acquisition lives in the two sibling adapter workspaces. Bring-up guides: [BRINGUP_TUTORIAL](hope_ws/BRINGUP_TUTORIAL.md), [SMOKE_TEST](hope_ws/SMOKE_TEST.md), [SHADOW_MODE](hope_ws/SHADOW_MODE.md). |
| `a3_deploy/` | The native C++ deploy runner, gate/rehearsal script suite, parity harness, and deploy runbooks (`a3_deploy_example/`); the MuJoCo/AimRT simulation fork with the real ball plant (`A3_MuJoCo_Sim/`); and the optional user-supplied URDF override location (`URDF/`). |
| [foxglove/](foxglove/README.md) | Operator console, managed lifecycle, startup checks, runtime diagnostics and stopped clock calibration. Deployment assets live under `a3/`, `helpers/` and `laptop/`; `tests/` is regression coverage, not robot installation content. |
| [`apps/a3_mujoco_serve/`](apps/a3_mujoco_serve/README.md) | Self-contained deterministic serve contribution: official A3 MuJoCo model/racket contact, legal-serve physics search, DLS IK, all-joint CSV export, replay validation, and the PR #18 high-level A3 runtime. |
| [agibot/](agibot/README.md) | A3 source robot models, vendor deploy/simulation references, clock synchronization and mounting hardware: the [v3 marker shell](agibot/mocap_sticker_shell_v3/README.md), [right wrist paddle flange](agibot/right_wrist_paddle_flange/README.md) and serving gripper STL. See the folder README for the complete map, printing units and hardware-specific guidance. |
| `mocap/` | Motion-capture frame/topic contract ([mocap/README.md](mocap/README.md)) and the preserved mocap reference documents (EN/ZH). |

## System Architecture

The managed field path uses a common gravity-up court frame. [Mocap setup](mocap/README.md) covers the stream origin, robot name and side conversion.

```text
Motive / NatNet                    CMTracker / VRPN
       ↓                                   ↓
NatNet2ROS2                           VRPN2ROS2
       ↓                                   ↓
optitrack_mct_relay                avatar_pro_vrpn_relay
       └─────────── court coordinates ─────┘
                           │
              ┌────────────┴────────────────┐
              ↓                             ↓
  /poses/planner_full                optical pelvis pose
  ball-state gate + packetizer              │
              ↓                             │
  /ball/flight_packet                       │
              ↓                             │
  HDU C++ Planner ← session HOME            │
              ↓                             ↓
  racket target, timing and side       MDU base input
              └────────────┬────────────────┘
                           ↓
  A3 pelvis IMU + joints → native Runner → joint targets
```

Ball poses carry position and, when available, orientation in ROS quaternion order `xyzw`. The [C++ packetizer and Planner](hope_ws/src/hope_planner_cpp/README.md#incoming-ball-prediction) can use measured or estimated spin, predict table contact and revise a committed target when streaming is enabled. The table is surveyed at setup. The managed bridges and the [standalone ROS examples](hope_ws/README.md) use different launch paths.

The [Python harness](a3_deploy/a3_deploy_example/reference/README.md) runs in plain MuJoCo. The [native C++ Runner](a3_deploy/a3_deploy_example/README.md) supports the MuJoCo/AimRT simulation and the A3 motion unit.

## Key Design Decisions

**Racket tracking is prohibited.** The competition stream represents the ball and the player bodies. The [managed receiver](hope_ws/README.md#managed-field-inputs) maps source names to the player frames. The table defines the static world origin. A `Table` asset is used for setup or training-data capture. No reflective markers may be placed on the racket, the robot's hand or the wrist link. Each robot infers the paddle's 6-DOF pose through forward kinematics from its root frame and joint encoders.

**Implementation scope.** The A3 has 31 actuated joints. The shipped receive bundles use ten 110-value `hitter_pure` frames per inference. The [native Runner](a3_deploy/a3_deploy_example/README.md) handles field deployment. SuperMimic uses PyTorch and MuJoCo-Warp. The separate Isaac Lab task is `HOPE-HitterPingPong-AgibotA3-v0`.

**Training stack.** The WBC training code builds on open-source [BeyondMimic](https://github.com/HybridRobotics/whole_body_tracking) (MIT license), from which the `hope_training/whole_body_tracking/` extension derives, plus [GMR](https://github.com/YanjieZe/GMR) (MIT license) for SMPL-X to robot retargeting and [GVHMR](https://github.com/zju3dv/GVHMR) for monocular video-to-SMPL-X extraction. This repository also publishes the complete validated forehand/backhand reference motions; see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) and the per-asset documentation for applicable terms.

## Supported Robots

The table below reports current repository implementation coverage.

| Robot | DOF | Status |
|-------|-----|--------|
| Agibot Expedition A3 | 31 actuated | SuperMimic and Isaac Lab training, ONNX export, MuJoCo evaluation, native C++ deployment and the separate AgiBot vendor example. |
| Unitree G1 | 29 | Discussed in the preserved reference design documents (`HOPE_*_Reference_Setup.md`) only; no shipped code path. |

## Coordinate Frame Convention

All contracts share a common world frame (ROS 2 REP 103):

- **Origin**: Near-side left corner of the table surface
- **X**: Toward opponent (along the 2.74 m table length)
- **Y**: Left (along the 1.525 m table width)
- **Z**: Up
- **Table surface height**: 0.76 m above floor

A Z-up source may use the HOPE corner or the table centre. The [managed bridge](hope_ws/README.md#managed-field-inputs) converts it to the above frame. The selector adjusts yaw and translation only. Verify physical vertical and table level independently. See [frame definitions](docs/interfaces/frames.md) and [mocap setup](mocap/README.md).

## Prerequisites

Each piece has its own dependencies — install only what the step you are on needs:

- **SuperMimic training** uses [MuJoCo-Warp and PyTorch](hope_training/supermimic_hope/README.md).
- **Isaac Lab training and export** use the pinned NVIDIA `grasping` Distrobox documented in
  [`docs/DISTROBOX_SETUP.md`](docs/DISTROBOX_SETUP.md); the checked working
  stack is Isaac Sim 5.1.0, Isaac Lab 0.54.2, PyTorch 2.7.0+cu128 and
  `rsl_rl` 3.1.2
- **MuJoCo evaluation / reference runner**: `mujoco`, `onnxruntime`, `numpy` (no GPU needed)
- **Planner workspace**: the Ubuntu 24.04/ROS 2 Jazzy `hope` Distrobox from the
  same setup guide (`rclpy`, `numpy`, `pyyaml`, C++ build dependencies)
- **Real arena** uses a Z-up [Motive/NatNet](NatNet2ROS2/README.md) or [CMTracker/VRPN](VRPN2ROS2/README.md) stream and [HOPE relays](hope_ws/README.md#managed-field-inputs). The managed receiver supports the robot name `UCB_A3`. See the [field setup checklist](docs/operations/field_setup_checklist.md) for commissioning.

## Related Repositories

| Repository | Purpose |
|-----------|---------|
| [HybridRobotics/whole_body_tracking](https://github.com/HybridRobotics/whole_body_tracking) | BeyondMimic training code — upstream of `hope_training/whole_body_tracking/` |
| [YanjieZe/GMR](https://github.com/YanjieZe/GMR) | General Motion Retargeting (SMPL-X → robot) |
| [zju3dv/GVHMR](https://github.com/zju3dv/GVHMR) | Video-to-SMPL-X pose estimation |
| [AimRT/aimrt](https://github.com/AimRT/aimrt) | Agibot's lightweight robotics middleware, used by the A3 MuJoCo sim and vendor deploy example |
| [google-deepmind/mujoco](https://github.com/google-deepmind/mujoco) | MuJoCo — physics for the evaluator and the reference runner |

The preserved reference design documents cite additional G1-era repositories
(`legged_control2`, `motion_tracking_controller`, mjlab); see
[REFERENCE_DOCS.md](REFERENCE_DOCS.md).

## References

- Su, Z., Zhang, B., Rahmanian, N., Gao, Y., Liao, Q., Regan, C., Sreenath, K., & Sastry, S. S. (2025). HITTER: A HumanoId Table TEnnis Robot via Hierarchical Planning and Learning. *arXiv:2508.21043v2*. [Project page](https://humanoid-table-tennis.github.io/)
- SMASH: Mastering Scalable Whole-Body Skills for Humanoid Ping-Pong with Egocentric Vision (University of Hong Kong). *arXiv:2604.01158*. [Paper](https://arxiv.org/abs/2604.01158)
- Hu, M., Chen, W., Li, W., Mandali, F., He, Z., Zhang, R., Krisna, P., Christian, K., Benaharon, L., Ma, D., et al. (2025). PACE: Physics Augmentation for Coordinated End-to-end Reinforcement Learning toward Versatile Humanoid Table Tennis (Purdue TRACE Lab, ICRA 2026). *arXiv:2509.21690*. [Code](https://github.com/purdue-tracelab/PACE-ICRA2026)
- Liao, Q., et al. (2025). BeyondMimic: From Motion Tracking to Versatile Humanoid Control via Guided Diffusion. *arXiv:2508.08241v4*. [Project page](https://beyondmimic.github.io/)
- Araújo, J. P., Ze, Y., Xu, P., Wu, J., & Liu, C. K. (2025). Retargeting Matters: General Motion Retargeting for Humanoid Motion Tracking. *arXiv:2510.02252*.
- Ze, Y., et al. (2025). LATENT: Learning Athletic Humanoid Tennis Skills from Imperfect Human Motion Data. *arXiv:2603.12686*.
- mjlab: A Lightweight Framework for GPU-Accelerated Robot Learning. *arXiv:2601.22074*.
- Peng, X. B., et al. (2024). SMPLOlympics: Sports Environments for Physically Simulated Humanoids. *arXiv:2407.00187*.

## Technical Sponsors

The HOPE open platform is developed with the support of our technical sponsors, whose humanoid and motion-capture hardware make the reference design possible:

- **AgiBot (Zhiyuan Robotics)** — humanoid robot platforms (Expedition A3 and related hardware). [agibot.com](https://www.agibot.com)
- **ChingMu (青瞳视觉)** — CHINGMU optical motion-capture systems (CMTracker / CMAvatar). [chingmu.com](https://www.chingmu.com)
- **OptiTrack — Leyard (NaturalPoint, Inc., a Leyard company)** — OptiTrack optical motion-capture cameras and Motive software. [optitrack.com](https://www.optitrack.com)

## License

This project is licensed under the [Apache License, Version 2.0](LICENSE). See [LICENSE](LICENSE) for the full terms.

Some starter materials are derived from or interoperate with third-party software and robot assets. See [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) for provenance and per-directory license notes.

## Contact

**Allen Yang**, Co-founder and CTO, Hitch Interactive (Intelligent Racing Inc.); Chair, AI Racing ROAR Platform, UC Berkeley; Founding Executive Director, VIVE AR Center, UC Berkeley

**Development team:** Franco Huang (lead), Jeremy Wei, Yikang Yu, and Jiayi Zhu.
