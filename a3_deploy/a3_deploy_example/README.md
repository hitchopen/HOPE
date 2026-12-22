# a3_deploy / a3_deploy_example

Use the [field checklist](../../docs/operations/field_setup_checklist.md) and [receive model catalog](models/README.md) to install the operator computer, HDU and MDU. The default is FT48. FT166 adds a field launcher with selectable body tilt. Match the [PPQ004 ball configuration](../../docs/operations/ball_physics_calibration.md) and model across endpoints. Staging a package does not activate the robot. See the [control contract](../../docs/operations/foxglove_runner_control_contract.md) for transitions and terminal serve recovery.

**`a3_deploy/` is a revised fork of the official AgiBot A3 deploy code.** This
directory documents the public HOPE deploy contract and ships **two runners with
two roles**:

- a **clean-room Python reference runner** (`reference/`) — the MuJoCo
  evaluation/simulation harness that implements the contract end to end, and
- the **native C++ runner** `a3_pingpong` (`src/`) — the hardware deploy path
  that was exercised on a real Agibot A3.

## What is and is not here

**Shipped (open):**

- The Python **reference runner** (`reference/`, package
  `a3_deploy_onnx_ref_pingpong`): builds the 110-D observation, runs the exported
  ONNX actor, consumes the planner's flat-wire commands, runs the swing lifecycle
  at 50 Hz, and drives the shipped MuJoCo model in-process.
- The **C++ runner sources** (`src/a3/a3_deploy_onnx_ref/`): AimRT-based, 110-D
  observation builder, fail-closed ONNX metadata loader, passive-neck handling,
  `--planner` mode consuming `std_msgs` flats, iceoryx body-drive, watchdog and
  safe-halt. Build support: `CMakeLists.txt` + `cmake/` modules,
  `setup_a3_env.sh` (fetches public ONNX Runtime and Unitree SDK2 releases), and `docker/`
  cross-build images (rockchip / thor).
- The shared **ActionAdapter** config and the **110-D runtime config** for the
  Python harness (`config/`), the tracked runtime assets (`assets/a3_runtime/` —
  reference serve clip + manifest), and the `joint_msgs` message sources the
  build depends on (`thirdparty/joint_msgs/`).
- Launch scripts (`scripts/`) for the sim harness and a documented real-hardware
  template.

Native regression tests in `src/a3/a3_deploy_onnx_ref/unit_tests/` are maintained
source, not robot runtime dependencies. Build the `run_tests` CMake target and
execute that binary directly; this target is not registered with CTest. Keep the
source checkout and checked-in CSV fixtures available when running it. Tests
cover normal mode transitions, terminal serve recovery and emergency precedence;
passing unit tests does not replace the hardware deployment checks above.

**Not shipped (you supply):**

- The AgiBot vendor runtime payload (SDK bundles, meshes, model binaries —
  multi-GB, vendor-gated). The vendor's own deploy example remains under
  `../../agibot/code_deployment/` with its build flow.

## Receive policy contract

| Piece | Spec |
| --- | --- |
| Observation | Each `hitter_pure` frame has 110 values. The four [field exports](models/README.md) take ten frames in chronological order, 1,100 values in total. |
| Action | 31 outputs. Apply the export's default pose, scales and target limits. The head stays at nominal. In policy order the passive head indices are 11 and 16, in backend order they are 3 and 4 (zero-based). |
| ONNX | Pair `policy/exported/policy.onnx` with its own `policy/params/deploy.yaml`. Check the manifest and use native `--inspect-policy` when staging. |
| Joint order | The [joint map](src/a3/a3_deploy_onnx_ref/include/a3_pingpong/pp_joint_map.hpp) translates between actor and SDK orders. |
| Command wire | The bundled native Planner profiles select schema 4 (20 doubles, world frame and HOME epoch) on `/racket/command_flat`. The Python reference parser accepts legacy schemas 1 and 2. See the [C++ Planner](../../hope_ws/src/hope_planner_cpp/README.md). |
| Lifecycle | `ready -> swing -> follow-through -> recovery -> ready`, one swing per flight, no state reset between balls. |
| Rate | 50 Hz. |

The 110-D observation, in order:
`base_ang_vel(3)`, `joint_pos(31, q-default_q)`, `joint_vel(31)`,
`actions(31, previous applied action)`, `projected_gravity(3)`,
`base_forward_xy(2)`, `base_target_delta_xy(2)`, `racket_target_rel_base(3)`,
`racket_target_vel_w(3)`, `time_to_strike(1)`.

The actor receives no separate swing-side feature. The Planner sends `swing_sign` on the wire. In shared-HOME streaming with final station control, an explicit revision on the locked side can pass the nearest-station check even if the other station is closer. The Runner still checks flight identity, timing, reach and velocity. See [incoming ball prediction](../../hope_ws/src/hope_planner_cpp/README.md#incoming-ball-prediction).

## Pelvis IMU tilt

For normal `--planner` play, [the Runner](src/a3/a3_deploy_onnx_ref/include/a3_pingpong/pp_policy.hpp) uses the authoritative external base when selected by the ONNX contract. Use [Setup → Body tilt](../../foxglove/extensions/hope-a3-console/README.md#body-tilt) with the FT166 launcher while stopped.

| Policy input | Mocap (default) | Pelvis IMU |
| --- | --- | --- |
| Body angular rate, `[0:3]` | Pelvis gyro | Pelvis gyro |
| Projected gravity, `[96:99]` | Applied optical orientation | Normalized pelvis IMU orientation when accepted |
| Forward XY, `[99:101]` | Applied optical heading | Same heading |
| HOME and target offsets | Optical position | Optical position |

The [FT166 launcher](models/foxglove_policies/model196000/ft166_196000/run_a3_pingpong.sh) initializes `HOPE_BASE_TILT_FROM_IMU=0`, then sets it to 1 only if its adjacent `base_tilt_from_imu` file contains `1`. Exporting the variable in the parent shell alone cannot override this launcher. The binary reads it at initialization. The native package builder's generated launcher lacks this file check.

In IMU mode the Runner removes IMU yaw and composes the remaining tilt with the applied mocap yaw. It checks quaternion norm greater than 0.5. If that check fails the optical attitude remains in use. The activation message appears only on first use. The pre-command fall and tilt checks in [a3_pingpong_main.cpp](src/a3/a3_deploy_onnx_ref/src/a3_deploy/a3_pingpong_main.cpp) call `observe_imu`, which still prefers fresh authoritative mocap. Policy gravity and guard gravity can therefore differ.

Use the external-base path when validating the option. `--oracle-pelvis` bypasses it. [FT166 training](../../hope_training/supermimic_hope/README.md#tilt-in-training-and-deployment) models optical delays and holds for gravity. Verify IMU mounting and compare logged gravity, heading and position before using the option in play.

### Does the pelvis IMU maintain absolute yaw?

[AgiBot's A3 sensor guide](https://open.agibot.com/docs/en/aimdk/a3/v3_2/dev_guide/07-06-sensor_data) lists the pelvis IMU but does not specify a magnetometer or a magnetic heading correction. The [HOPE subscriber](src/a3/a3_deploy_onnx_ref/src/a3_io/subscribers/pelvis_imu_sub.cpp) reads orientation, angular velocity and linear acceleration. This interface alone cannot establish whether the hardware uses a compass internally.

A quaternion can report yaw relative to a startup frame. Gravity constrains tilt and leaves rotation around vertical undetermined. See [ROS IMU conventions](https://reps.openrobotics.org/rep-0145/). Even a north-referenced heading would need alignment to the table. Use the calibrated mocap frame for table-relative yaw in both modes.

## Model17400 receive-only reference bundle

This historical example requires a separately supplied model17400 export. For current field packages use the [catalog](models/README.md).

Build a complete target-matched Runner distribution, then stage the model17400
export without editing its metadata or deploy parameters:

```bash
python3 scripts/prepare_model17400_bundle.py \
  --package /path/to/model17400 \
  --runner-dist /path/to/target-runner-dist \
  --output /path/to/new-staging-directory
```

For cross staging, add `--inspection-runner-dist /path/to/native-runner-dist`
from the same source. The helper checks policy/deploy identities, inspects the
native contract, rejects mixed ELF architectures and emits the deployment,
Planner profile and HDU/MDU catalog entries. It does not install or start hardware.
See [the installation procedure](../../foxglove/extensions/hope-a3-console/README.md#model17400-receive-policy).

Deploy model17400 with PPQ004 on both Planner and packetizer and a live mocap
base stream. Its immutable session HOME and exported support parameters must
match the generated Planner profile. This bundle is receive-only; serving and
Kernel mode are not qualified. Source-tree simulation and regression fixtures
are not copied into the runtime distribution.

## PD Stand transition

The C++ runner enters PD_STAND over **5 seconds** by default. It smoothly
interpolates from the measured joint pose to the stand pose while increasing
Kp/Kd to the original standing gains. Entry joint velocity decays over 0.25 s
instead of being extrapolated across the full transition.

Set `--pd-stand-blend-sec S` to change this duration (finite and positive).
This setting is independent of `--motion-blend-sec` and
`--policy-entry-blend-sec`; the policy entry duration remains unchanged.

## Base pose freshness and operator links

The [MDU base input](src/a3/a3_deploy_onnx_ref/include/a3_pingpong/pp_planner_input.hpp) uses a **100 ms** source-age limit for timestamped pose admission. In normal `--planner` play, receipt age above **20 ms** marks a pose held. Reuse preserves the optical pose without refreshing its timestamp. With IMU tilt enabled, roll and pitch can still update during that hold.

The [command loop](src/a3/a3_deploy_onnx_ref/src/a3_deploy/a3_pingpong_main.cpp) uses a **750 ms** rescue limit for the last admitted optical update. When the required pose is unavailable, [Runner control](src/a3/a3_deploy_onnx_ref/include/a3_pingpong/pp_runner_control.hpp) changes MOTION to PD_STAND or requests serve recovery in SERVE. The timeout measures input age. The physical transition takes additional time. The mocap requirement excludes `--kernel-mode` and `--serve-only`.

**Operator disconnects.** The current native entry point does not call `RequireOperatorHeartbeat` or `ObserveOperatorHeartbeat`. Do not assume closing the Console or losing its relay independently triggers recovery. Verify the installed build and follow the [hardware qualification procedure](../../docs/operations/robot_runtime_policy.md#required-live-validation-before-deployment).

## Building the C++ runner

Use the Ubuntu 24.04/ROS 2 Jazzy `hope` Distrobox created by
[`docs/DISTROBOX_SETUP.md`](../../docs/DISTROBOX_SETUP.md); its canonical
package list includes the CMake, compiler, ZeroMQ, Eigen, YAML, GTest and zlib
dependencies used here. Then:

```bash
distrobox enter hope
source /opt/ros/jazzy/setup.bash
cd "$HOME/workspace/HOPE/a3_deploy/a3_deploy_example"
source setup_a3_env.sh        # ROS 2 env + public ONNX Runtime and Unitree SDK2
cmake -S . -B build
cmake --build build --target a3_deploy_onnx_ref_pingpong -j4
```

`cmake/` provides the AimRT fetch/patch modules; `docker/` contains the
rockchip/thor cross-build images for the robot's motion unit. The runner binary
subscribes the flat topics in `--planner` mode and drives the robot (or the
AimRT MuJoCo sim) over the vendor body-drive interface — operational guidance in
`../../docs/RUN_ON_AGIBOT.md`, backend architecture in
[README_robot_io_backend.md](README_robot_io_backend.md).

## Configuration

- Keep the matched policy, deploy YAML, launcher and `planner/model<id>.json` from the [selected bundle](models/README.md). Verify both board catalogs.
- Use the AimRT configuration selected by the installed launcher for the target transport. Check the actual Runner and Planner identities at startup.

## Running on real hardware

Complete simulation, bench, tether, e-stop, and low-gain verification before any
free-standing run. The vendor backend's gains, limits, and e-stop stay
authoritative; the public code never sets, probes, or bypasses them.
The hardware path is the C++ runner plus the licensed AgiBot vendor payload,
started through the [managed lifecycle](../../docs/operations/foxglove_lifecycle.md).

## License

Apache-2.0 (see the repository `LICENSE`). Copyright holder for the reference
runner: Intelligent Racing Inc. (dba Hitch Interactive). The MuJoCo sim under
`../A3_MuJoCo_Sim` carries its own Mulan PSL v2 license; vendor-derived sources
keep their own headers.
