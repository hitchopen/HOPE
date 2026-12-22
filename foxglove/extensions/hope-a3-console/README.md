# HOPE A3 Console

Install the bundled [field Console](hopeopen.hope-a3-console-2.2.0-beta.10.field.49.foxe) in Foxglove Desktop, reload the window and import the [field three-view layout](../../layouts/field_three_view.json) or the [Live 3D layout](../../layouts/console_3d.json) (Console, live ball state and the 「HOPE Live 3D」 panel). The [computer and robot setup checklist](../../../docs/operations/field_setup_checklist.md) covers the acquisition host, HDU/MDU and recording acceptance.

## Field setup

1. Install matching Laptop relays and packetizer, HDU supervisor, field helpers and control bridge, and MDU Runner and model slots. The [field catalog](../../../a3_deploy/a3_deploy_example/models/README.md) ships FT48, FT89, FT128 and FT166. The Console also recognizes models outside this release. Check the robot's readback for the available models and capabilities.
2. While stopped, choose the operator computer, source, world frame and player in **Setup**. Confirm the configuration to reconnect the managed receiver. A pending edit still allows model, tilt, ball or CSV selection when available. START requires confirmation. Wait for each choice to be read back from the robot.
3. Check the live pose, end of the table and PPQ004 physics before START. The four field bundles support receiving only. Use Stand and then Receive when enabled. For a serve test without mocap, see [Serve test](#serve-test).

**Disconnecting the Console does not command a stop.** In normal play the native Runner tracks optical updates, marks holds after 20 ms and uses a 750 ms rescue limit. See [base pose freshness and operator links](../../../a3_deploy/a3_deploy_example/README.md#base-pose-freshness-and-operator-links) and the [hardware qualification procedure](../../../docs/operations/robot_runtime_policy.md#required-live-validation-before-deployment).

## Body tilt

1. Stop the system, select a live mocap source and choose **FT166 196000**. In this release only the FT166 field slot exposes **Setup → Body tilt**. The row is hidden in serve-test mode and until the robot reports a supported selection. If it stays hidden, check the MDU launcher, Console and robot helpers.
2. Select **Pelvis IMU** and wait for the robot to confirm. The setting is saved per model and takes effect on the next START. The Console warns that the IMU mounting angle is uncalibrated. Hoist the robot for the first run and follow the field qualification procedure.
3. In the Runner log, `base_tilt_from_imu=1` confirms the request. Look for `[pp] base roll / pitch from the pelvis IMU` on first actual use. This message does not certify every sample. To revert, stop, choose **Mocap** (default), confirm the readback and start again.

中文界面选择 **配置 → 身体倾角 → 骨盆 IMU**。停机后设置，按模型保存，下次 START 生效。首次使用请按界面提示吊起机器人检查。恢复默认时选择 **动捕**。

Only the policy's roll and pitch change source. Position and yaw still require mocap. This setting cannot level a table or correct ball coordinates. See [Runner fallback and checks](../../../a3_deploy/a3_deploy_example/README.md#pelvis-imu-tilt) and [training differences](../../../hope_training/supermimic_hope/README.md#tilt-in-training-and-deployment).

## Incoming ball prediction

The Laptop remembers seven switches per model. Pre-net command, continuous updates, serve-bounce spin, flight spin, own-side bounce spin and post-bounce prior correction take effect on the next ball. For prior correction, enable continuous updates. The seventh switch counts a sufficiently fast first bounce on the far half as a new incoming serve. It defaults off and changes ball classification immediately. Check the [packetizer settings and readback](../../../hope_ws/src/hope_planner_cpp/README.md#incoming-ball-prediction) if an option is unavailable.

## Live 3D

The [Live 3D layout](../../layouts/console_3d.json) combines the Console, a compact ball-state strip and a shoulder view with a strike comparison table. Drag to rotate, right-drag to pan, scroll to zoom and double-click to reset. The last strike remains visible until the next one. A grey robot and dimmed pose values with an age indicate missing mocap. The displayed pose cannot verify the Runner's tilt source.

## Ball acceptance range

**Y filter: only hit balls inside these boundaries** previews the allowed lane locally. Enter the left boundary (larger Y) first and the right boundary (smaller Y) second, in metres. The Console draft starts at about −0.554 and −1.30 m. The four bundled Planner profiles start with filtering disabled. Saved values can override defaults.

Use **Apply to Planner** while connected. Check the enabled flag and bounds in fresh Planner diagnostics. Moving the bars or restoring a saved layout only changes the preview until applied.

## Connection and development

The three-view layout uses `ws://127.0.0.1:8767`. Direct HDU commissioning uses `ws://<HDU-IP>:8766`. The panel publishes session-bound echoes on `/hope/runner/operator_echo_hdu_flat`. See the [control bridge allowlist](../../a3/bridge_params_control.yaml) for the named services. The lifecycle configuration server accepts only its defined fields, including `world_frame`, and confirms changes while stopped.

```bash
npm ci
npm run lint
npm run package
```

Install the generated `.foxe` through Foxglove Desktop's Extensions screen,
then import either field layout linked above.

## Keyboard shortcuts

The [keyboard handler](src/runnerShortcuts.ts) sends actions to the active Console. Check the selected robot, live mode and enabled controls first.

| Key | Action |
| --- | --- |
| **I** | Stand (HumanLike walk stand). |
| **↑** | Request PD Stand. |
| **R** | Receive. The Console can switch to the receiver role before sending Ready. |
| **D** | Reposition. Check the resulting mode after docking. |
| **S** | Current serve stage when available. Release and press again for the next stage. |
| **← + →** | Runner Passive. This removes active support by setting gains to zero. |
| **Numpad 8/5, 4/6, 7/9** | In HumanLike Stand, hold to move forward/back, move left/right or turn left/right respectively. Release to stop. |

Serve commands can send immediately. The motion buttons retain their mode and freshness checks. The no-mocap test omits Receive and Reposition.
Typing in inputs, IME composition, Ctrl/Alt/Meta combinations and open
confirmation dialogs suppress shortcuts. Held keys do not repeat commands;
release both arrows before another Passive chord. Changing focus, clicking or
leaving the window clears held keys. If multiple visible Consoles are open,
click the Console to control first; a key is sent to only that Console.

## Mocap setup

**World frame** describes the stream's origin. Select **HOPE** for the P1 left table corner or **Table centre** for the HITTER origin. Both assume Z up. Table centre starts with P1 on the −X end. For Motive, check the measured end line after confirmation. If offered, use **Correct the direction from the measured position**, confirm again and verify the position. Before the side transform, P1 must be behind X = 0 and P2 beyond X = 2.74 m. A wrong end requires checking both the player and the source frame.

Motive P2 rotates all poses by 180° about the table centre. For VRPN set the server, port, units and matching [pants profile](../../../docs/operations/vrpn_pants_profiles.md). The relay determines the physical end separately. See [managed field inputs](../../../hope_ws/README.md#managed-field-inputs).

**Reconnect mocap** can also run during startup, play and shutdown. A live session may ask for a second click because the pose gap can send the robot back to PD Stand. Verify tracking again before resuming.

In mocap-dependent play, Ready and Serve require a fresh safety receipt from the current Runner boot and usable base/TF evidence. Only a fresh Runner receipt for a pelvis-independent mode can exempt that mode. Check the selected model and session before commissioning. [Field acceptance](../../../docs/operations/field_setup_checklist.md)

### Motive assets

Set Streaming Up Axis to Z, enable Rigid Bodies and enable Labeled Markers for the visibility audit. The [P1/P2 12-sticker files](../../../agibot/mocap_sticker_shell_v3/motive_asset/README.md) match the corresponding physical patterns. Preserve the pelvis pivot and axes.

The default `localization_source:=motive_live` uses the streamed ModelDef. Managed receivers accept `UCB_A3` at either end and preserve the canonical `UCB_P1` / `UCB_P2` names downstream. **ASSET ACCEPTED** confirms structure and identity. The visible/defined count follows the live definition. Verify physical alignment and the table frame separately. Live mode uses no calibration JSON. Runner captures shared HOME on policy entry.

For the pinned 12-marker check use `localization_source:=motive_asset`. The legacy measured calibration path uses `localization_source:=calibration start_calibration:=true`.

## Serve test

Select **Mocap system → None** and confirm while stopped. This replaces the former Kernel selector. The robot needs a compatible serve model installed. It saves the prior selection and switches to a serve test without mocap, Planner or receiving. Each serve returns to Stand. Stop the test before using **Connect mocap** to restore the previous source and model. Verify both before START.

For a supported Pure Serve upload, the MDU validates the full31 serve025 CSV with `--validate-serve-timeline` before backend initialization. Files are stored by SHA-256 and checked again at launch. A failed upload preserves the prior selection. Uploading a CSV cannot add a serve transition to a receive-only model.

## Recording

The HDU's `DistributedRecorder` coordinates Laptop, HDU and MDU capture. Recording starts OFF after supervisor boot and starts automatically after a successful START. The recording row controls MCAP, Runner traces and observations, Planner and mocap/flight CSVs, and MDU body-drive/IMU capture. The no-mocap test needs only the MDU worker.

Check the segment identity and recording state. Closing the panel leaves recording active. To end capture without stopping the Runner, select OFF and wait for OFF. System STOP requests closure as part of shutdown. Routine diagnostic logs remain active.

STOP can finish while recordings are still being copied to the Laptop. Check the recording row for transfer progress. The matching [log collector](../../a3/hope_log_collection.py) retries failures and yields to START and time calibration. Verify the files arrived before treating the capture as complete.
See [three-machine recording](../../../docs/operations/foxglove_lifecycle.md)
and the [field runbook](../../../docs/operations/deploy_and_gate3.md) for capture
contents, collection and the distinction between exporting and stopping.

The field API is `/hope/field/command`, a dedicated `SetParameters`-shaped
service accepting one string parameter named `request` with a fixed JSON
operation. Status is `/hope/field/status`. Content is sent as JSON on SSH stdin
to fixed laptop/MDU helper endpoints; clients cannot choose remote commands or
destination paths. Persistent selections are in
`/var/lib/hope-lifecycle/field/selection.json`; MDU CSVs are in
`/agibot/hope-field-assets/`. The writable MCAP directory is
`/agibot/data/bag/hope_pingpong_telemetry/`.

For changes to the marker monitor, rebuild Laptop `hope_bringup` and update the staged monitor and runtime helper. For model or tilt support, install the matching `hope_policy_models.py`, `hope_field_operations.py`, `hope_lifecycle_supervisor.py`, control bridge configuration and MDU slots. See the [release notes](CHANGELOG.md) for component dependencies.

The gripper indication is intentionally command-publication telemetry, not a
finger or ball sensor. The operator loads only after the raised hand has
stopped, clears the loading/swing area before play, and has a person ready
before an aborted retained-ball OPEN.

The CPU card reports aggregate HDU load and the process with the largest CPU
delta. E-stop is assert-only: the panel follows the persistent HDU latch and
does not expose a reset operation.

The system-lifecycle card is backed by the separately installed HDU supervisor
documented in `docs/operations/foxglove_lifecycle.md`. `START SYSTEM`
replaces runbook STEP 0/1/2A/2B/4/5 and leaves the Runner in PASSIVE; it does
not replace physical robot support or access to the hardware E-stop.

`TIME CALIBRATION` is a separate attended maintenance action for runbook 10.4.
It is enabled only with confirmed network configuration, a stopped lifecycle,
and a fresh NTP gate (passing or failing). The fixed root coordinator stops MDU consumers
before HDU consumers, performs at most one hard-step per attended request,
restores in dependency order, and publishes persistent status after the expected
temporary 8766 disconnect. Before preflight it may recover only an exact,
same-boot MDU `STOPPED` receipt created by the managed helper; arbitrary stopped
services remain fail-closed. Structured helper reasons are shown directly in
the panel. It shares an exclusive operation interlock with `START SYSTEM`; the
panel exposes no clock parameters or shell input. The NTP hard gate is selected
source + Leap Normal + at most 10 ms wall-clock offset. Chrony Skew is displayed
as frequency-uncertainty audit telemetry and is deliberately separate from the
ROS 2 message-latency card.

## Ball physics choice

All four supplied receive bundles require **PPQ004**. The selector also recognizes Berkeley and PPQ002 for other installations. Make changes while stopped. The matching backend saves the profile on HDU and Laptop and attempts to restore the previous settings on failure. Verify each endpoint and reconnect the managed receiver if it still reports an older profile. START checks the actual ROS parameters before HAL/Runner launch.

Deploy the matching supervisor, field operations, `hope_ball_models.py`, lifecycle
helpers and bringup launch files. `/hope/field/status.ball_model_status` is refreshed
every 15 seconds from both machines' effective configuration and all 14 live ROS
parameters. Directly installed configurations are identified even without a saved
overlay selection. The dropdown uses this verified configured model, while the
status distinguishes CONFIGURED, LOADED, MISMATCH and UNAVAILABLE and shows each
node separately. Missing or older-than-45-second verification is shown as waiting,
never as a current model. A stopped node is not labelled loaded. Normal START
checks both configurations and rejects any running process with different physics;
Kernel operation retains its independent admission path.

### Runtime plane selector

Ready controls now include **击球平面 · 下一球**. On an upgraded Planner,
START does not lock this selector: fixed/session HOME, per-ball current position,
or posture-stable updates apply only to a new ball. Current commands remain
frozen. The panel reads back requested mode, last actual flight, reference X,
world plane X and the offset exported by the loaded policy. Unknown/stale Planner
state disables editing. No Runner restart, rearm, or HOME recapture is requested.

The selection resets to the Planner startup default on restart. The experimental
stability gate uses 200 ms of waiting/low XY speed/low angular speed/low tilt;
it has no foot-support measurement. Runner/Planner must both support schema-5
per-flight references; installing this UI alone does not upgrade them.

### 击球力度 scale

击球力度的初始倍率由所选模型及已保存的设置决定。START 后可以输入非负倍率并点击
「应用力度」；面板等待 `/planner/diagnostics` 回读确认，显示当前设置及最近已发送目标使用的倍率。
`0.8` 表示球拍目标速度向量乘以 `0.8`，`1.2` 表示乘以 `1.2`，`0` 表示零目标速度。
服务 `/hope/planner/set_hit_speed_scale` 使用 `SetParametersAtomically`，只接受一个
`scale(double)`。控制桥 :8766 需要加载新增的精确服务白名单。

修改作用于后续新发布的目标；one-shot 模式下已提交的球及其重复数据不重新计算。
倍率不会修改目标位置、法向、击球时间、Runner 模式或发球 CSV；Kernel 模式不经过 Planner，故禁用此项。
启用 `hit_speed_scale_state_file` 后，Planner 先保存再确认，重启时恢复。无保存值时，FT48 和 FT128 的初始倍率为 1.0，FT89 为 0.85，FT166 为 0.80。请核对 Planner 回读值和 `hit_speed_scale_persistent`。
这是 Stage 3 规划后的球拍速度倍率，原规划的出球速度、落点和过网预测仍对应未缩放解，不能视为倍率后的落点保证。


### 回球飞行时间

力度旁的「回球飞行时间（秒）」可在 START 后输入并应用。它控制击球后到目标落点的
期望飞行时间，不是来球剩余时间或击球触发延迟。服务 `/hope/planner/set_flight_time`
使用 `SetParametersAtomically`，只接受一个正的有限 `flight_time_s(double)`，不得超过
Planner 回读的预测时域上限。Kernel 模式、旧后端或状态过期时不可操作。

未应用前沿用 `delta_t_flight`（硬件默认 0.50 秒）及现有正反手覆盖值；应用后统一覆盖
正反手，只影响后续新目标，已提交球及其重复包不重新规划。面板显示当前正反手时间、
最近已发布目标的设定时间和求解预测时间。求解器仍可采用原有备用飞行时间，所以设定
不保证等于预测；预测对应力度缩放前的物理解，也不是实测落地时间。

配置 `flight_time_state_file` 后先原子保存再确认，重启恢复。各模型独立保存，例如 FT166 使用
`/var/lib/hope-lifecycle/ft166_196000_flight_time.state`。写入失败保留原值，没有保存配置时
面板明确提示。启用此功能需要更新 Planner、控制桥服务白名单和 Console；单独更新
面板不能让旧 Planner 支持热调节，不需要为每次调参重启。

### 连接目标与配置保存

顶部机器人 IP / CONFIRM 连接通过 Foxglove 官方 deep link 打开目标 `:8766` 数据源，
不调用旧机器人的配置、停止或启动服务。原面板等待切换时锁定操作，可明确取消。
新机器人回读后重新加载它的配置，Y 草稿按机器人地址隔离。该入口不改变机器人网卡 IP。

停止状态下 CONFIRM CONFIG 原子保存动捕、裤子、夹爪等选择；动捕相关字段变更时，
受管重连 Laptop 接收器。接收器归属于另一台机器人或无法核实归属时拒绝停止它。
保存与连接失败分别报告；只有新鲜位姿和标记点才显示“动捕数据已连接”。
配置保存在机器人 config.json；球模型选择在 field/selection.json，参数在两端 ball_physics.json；
各模型的力度和 Y 范围分别保存在机器人 `/var/lib/hope-lifecycle/` 目录下，例如 `ft166_196000_hit_speed_scale.state` 和 `ft166_196000_y_filter.state`。
这些都是运行配置，不会因打开面板而被源码默认值覆盖。

Manual TIME CALIBRATION is available even when NTP already passes, and can be
requested again after a successful COMPLETE. Each request requires fresh STOPPED
lifecycle evidence, confirmed configuration and operator confirmation. Failed or
interrupted calibration remains locked for recovery; a successful clock status
does not bypass stopped-consumer checks or final clock qualification.

## Operator ball-state gate

The Laptop packetizer classifies normalized P1/P2 tracks and filters both ball channels. Receive sends the local Ready intent to arm OPPONENT_SERVE. Serve arms SERVE. Stand or Stop closes the gate until another local Ready or Serve. Runner feedback does not control the classifier. Base traffic continues independently. Forecasts are advisory. A held ball alone does not count as a launch.

Install the matching packetizer, bringup launch files and bundled field Console.
Foxglove Desktop requires one-time pairing with the runtime's private
`hope-ball-controls.key`; status is at `http://127.0.0.1:8768/ball-state`.
See [state rules, installation, tests and rollback](../../../docs/operations/laptop_ball_states.md).
This operator-only integration preserves the field scheduling and physics
settings and changes no HDU/MDU service. It cannot recall a previously sent target.

## Model17400 receive policy

The historical model17400 receive-only package uses PPQ004. Its staging commands and hash checks are in [model17400 runtime alignment](../../../docs/operations/deploy_and_gate3.md#model17400-pr87-runtime-alignment). For FT48, FT89, FT128 or FT166 use the [field setup checklist](../../../docs/operations/field_setup_checklist.md).
