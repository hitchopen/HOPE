# HOPE 现场装机与验收清单

适用于使用 Foxglove 的 A3 现场系统。首次装机先完成[现场电脑 setup](#电脑首次安装)，再依次配置[机器人 HDU 和 MDU](#机器人首次安装)。已装好的机器直接使用[每次到场 checklist](#每次到场)。换机器人、换板、重刷 BSP 或更换采集电脑时，重做对应设备的首次验收。

## 先取同一版源码

在现场电脑的新目录克隆。Mac 桌面和桥接虚拟机都取同一提交。已有现场 checkout 可继续保留。

```sh
git clone --branch main --single-branch https://github.com/hitchopen/HOPE.git HOPE-field
cd HOPE-field
git rev-parse HEAD
git status --short
```

记录当前检出的提交和本地差异。新装默认使用 **A3 系统 v3.2.17、SuperMimic 1.0 FT48-137000（`model137000`）和 PPQ004**。FT48 仅接球，随仓库提供 ONNX、deploy YAML、Planner profile 和 launcher。现场 Console 使用 `2.2.0-beta.10.field.50`。实际部署结果以 HDU、MDU 的选中项和文件 SHA-256 回读为准。[模型 catalog](../../a3_deploy/a3_deploy_example/models/README.md)

用已有硬件上的 `machine-id`、boot ID 和安装回执识别目标设备。新装时对比这三个位置：源码包内的 package.json、Foxglove 已安装扩展，以及重载后当前窗口打开的布局和实时数据源。

## 电脑首次安装

| 设备 | 安装顺序 | 通过依据 |
| --- | --- | --- |
| Linux 现场机 | 安装 Git、Distrobox/Podman、SSH、rsync、tmux 和 Foxglove Desktop。按环境手册 §3 建 Ubuntu 24.04 的 `hope` 容器并装 ROS 2 Jazzy。按首次部署手册 §2.2–2.3 构建两种动捕后端、球包器及消息，装 Laptop helper、marker 配置并设定真实 `HOPE_ROOT`。§3 配置 Laptop→HDU、Laptop 经 HDU→MDU、HDU→Laptop、HDU→MDU。 | 在 `hope` 内 source Jazzy 和本次 overlay。能找到 `vrpn_mocap/client_node`、`motion_capture_tracking_node`、`hope_ball_flight_packetizer` 和 `hope_msgs/msg/BallFlightPacket`。SSH 在部署账户下可免交互连接。 |
| Apple Silicon Mac 现场机 | 桌面装 Foxglove。ARM64 Ubuntu 24.04 虚拟机配置有线桥接和独立 LAN 地址，装 Docker Engine。在 guest 构建 operator 镜像、填写私有配置、设置 SSH 身份。按 Mac 手册在 STOPPED 窗口依次执行 `up`、`bind`，在 Mac 打开 `commission`，再由 guest `select-mac`、`status`。 | HDU 能回到 guest 地址。回读 `operator_profile=mac` 和预期 Laptop IP。Mac 切到 `view` 后，Foxglove、球状态和模型服务分别经 8767、8768、8769 转发。采集和 MCAP 最终按下文验收。 |
| Windows 动捕电脑（使用时） | 按场地选择 Motive/NatNet 或青瞳 CMTracker/VRPN。配置网卡、时间源、球和本机 P1/P2 刚体。VRPN 另核对端口、m/mm、裤子资产和世界坐标确认。 | 在发送端观察刚体、球与递增时间戳，再到采集机检查相同轨迹和方向。保存动捕主机的时间源及相对偏差。 |

[Linux 环境](../DISTROBOX_SETUP.md) · [Linux 首次部署与 SSH](foxglove_first_hardware_test.md) · [Mac 独立现场机逐步安装](mac_field_operator.md) · [动捕配置](foxglove_mocap_setup.md)

**Linux 三视图**。在 Foxglove 安装本次源码随附的 Console，重载窗口，导入现场布局。首次配置先连本次 HDU 的 `ws://<HDU-IP>:8766`，在 STOPPED 确认 Linux profile、地址和动捕设置，执行当前机器的受管动捕连接。Laptop helper 会生成 `~/.config/hope-foxglove/laptop-runtime.env`。若该文件缺失或指向旧机，先回到直接连接核对配置和接收器。文件与目标一致后，在 Linux 仓库根目录执行以下首次安装命令。

```bash
bash foxglove/laptop/install_host_bridge.sh
install -Dm644 foxglove/laptop/hope-live-scene.service "$HOME/.config/systemd/user/hope-live-scene.service"
systemctl --user daemon-reload
systemctl --user enable --now hope-live-scene.service
systemctl --user is-active hope-host-bridge.service hope-live-scene.service
```

在 Foxglove 选择 `ws://127.0.0.1:8767`。核对当前窗口的 Console 版本、布局、持续更新的 `/hope/live/telemetry`、实际关节与三视图模型。现场版使用 `field_three_view.json`；要看实时 3D 画面，导入 `console_3d.json`（Console、实时球状态和「HOPE Live 3D」面板）。如果只有桌和骨盆，分别检查布局、数据源和 MDU 关节反馈。球状态的本机配对见球状态指南。[Console 安装包](../../foxglove/extensions/hope-a3-console/hopeopen.hope-a3-console-2.2.0-beta.10.field.50.foxe) · [现场布局](../../foxglove/layouts/field_three_view.json) · [球状态与配对](laptop_ball_states.md)

## 机器人首次安装

准备与目标机器匹配的厂商 BSP/SDK、Rockchip sysroot、夹爪配置和场地标定。按下列步骤安装 HDU 和 MDU，然后为两块板初始化 FT48。分别登记软件安装、START 到 PASSIVE 验收和实机接球结果。

先记录两块板的机型/BSP、架构、boot ID、SSH 指纹、网口和旧部署位置。保存现有配置、unit/drop-in、二进制和策略摘要及回退副本。需要切换服务或部署包时，在有人值守、机器人有可靠物理支撑、实体急停可用的 STOPPED 维护窗口操作。

**HDU（控制与规划）**

- [ ] 配置现场网络及 DDS peers、HDU 的 chrony 上游和对本次 Laptop 的授时 ACL。核对 HDU→MDU 内部 PTP 链路，按 BSP 选择标准或 guarded 校时流程。[时钟基线](clock_baseline_installation.md) · [guarded BSP](guarded_clock_calibration.md)
- [ ] 安装原生 Jazzy 与匹配的消息、Planner、bringup、transport relay、monitor、bridge、现场 helper、身份/配置回读和校时服务。设置 `HOPE_HDU_OVERLAY` 指向已安装的 overlay，再核对 `ros2 pkg prefix hope_msgs`、`ros2 pkg prefix hope_planner_cpp` 及消息接口。
- [ ] 检查 `systemctl cat hope-lifecycle-supervisor.service`、当前 PID 和有效 drop-in。本版本随附的 unit 启动 `hope-operations`。已有机器人沿用其匹配的控制栈，只保留一个控制 owner。空白 HDU 先按[首次初始化 reference owner](foxglove_lifecycle.md#first-install-only-initialize-the-reference-owner)建立状态目录和硬件锁，再按手册分别 stage、activate 并验收。安装 Mac 接管需要匹配的身份模块、supervisor 和受限 helper。[HDU 安装与回退](../../foxglove/a3/native/README.md#installation-and-qualification) · [逐机安装与验收](new_robot_commissioning.md)
- [ ] 将 FT48 Planner profile 安装到本机策略目录，按下文生成 HDU catalog。保留本机地址、账号、标定及已有 drop-in。

**MDU（HAL 与 Runner）**

- [ ] 从对应 BSP 的 sysroot 交叉构建 Rockchip ARM64 Runner。将完整运行包安装到新的版本目录，保留前一槽位，确认运行账号能写 `logs/`。包内包含 ARM Runner、库、配置、FT48 的 ONNX/deploy、launcher 和所需资源。[构建与槽位部署](deploy_and_gate3.md#6-cross-build-and-stage-a-hardware-package) · [运行包与夹爪核对](new_robot_commissioning.md#44-runner-runtime-目录必须可写)
- [ ] 安装匹配 BSP 的 HAL、ELink scheduler、夹爪资产及权限；用下节命令复核。分别验证 HDU 与 MDU 的 PTP 进程、时钟 owner、偏差和跨板消息时间。维护窗口内核对重启后的网络、服务、时钟和策略选择。[新机 commissioning](new_robot_commissioning.md)

### A3 系统与 ELink 预检

两块板都记录完整系统/BSP 版本及机型。默认系统版本为 **v3.2.17**。ELink 按具体机型、配置及 `aimrt_main` / `libhal_elink_pkg.so` 的完整摘要审核。通用 MDU helper 的审核范围是 `A3_T3D0` 和已批准的二进制组合。按现有机型流程安装匹配的 helper，再在 MDU 上用运行账户执行：

```bash
cat /agibot/data/info/model
python3 /usr/local/libexec/hope_elink_scheduler.py check-hardware \
  --lifecycle /usr/local/libexec/hope-lifecycle
sudo -n /usr/local/libexec/hope_elink_scheduler.py check-privileges
```

保存两项检查结果。若该 v3.2.17 出厂组合或其他 BSP 版本报 `ELINK_HARDWARE_PROFILE_NOT_AUDITED`，请记录完整固件版本、机型及两个二进制的 SHA-256，交维护者审核对应组合，待审核通过后再进行 START 验收。[ELink 安装及已审核组合](foxglove_lifecycle.md#elink-startup-checks-and-runtime-diagnostics) · [机型差异](new_robot_commissioning.md#43-elink-scheduler-必须匹配-helper-与厂商-bsp)

### FT48 首次安装及选择

1. 在构建主机安装与目标 BSP 对应的 sysroot，然后从仓库根目录运行以下命令。这次构建使用 Rockchip 配置的核分配。部署前按目标 BSP 核对这些核的可用性，并设定 `HOPE_DEPLOY_SLOT` 为 MDU 上计划使用的新绝对路径。[sysroot 与槽位说明](deploy_and_gate3.md#6-cross-build-and-stage-a-hardware-package)

   ```bash
   export HOPE_ROOT="$(git rev-parse --show-toplevel)"
   export HOPE_POLICY_DIR="$HOPE_ROOT/a3_deploy/a3_deploy_example/models/foxglove_policies/model137000/ft48_137000/policy"
   (cd "$HOPE_ROOT/a3_deploy/a3_deploy_example" &&
     bash scripts/build_a3_deploy_pkg.sh --arch rockchip \
       --runtime-cfg src/a3/a3_deploy_onnx_ref/config/a3_runtime_config.pingpong.hitter_pingpong.rockchip.yaml \
       --policy-dir "$HOPE_POLICY_DIR")
   ```

2. 构建完成后，在同一构建主机为两块板生成各自的 catalog。下例使用默认构建输出目录。将 MDU 槽位和 HDU Planner profile 的实际安装路径写入本次部署记录。脚本核对仓库发布 manifest 和包内策略摘要，安装 FT48 launcher 到本地主机上的新构建目录，再生成两个待安装的 catalog 文件。

   ```bash
   FT48_ROOT="$(dirname "$HOPE_POLICY_DIR")"
   RUNNER_DIST="$HOPE_ROOT/a3_deploy/a3_deploy_example/dist/a3_deploy_rockchip"
   CATALOG_OUT="$(mktemp -d)"
   python3 - "$FT48_ROOT" "$RUNNER_DIST" "${HOPE_DEPLOY_SLOT:?set the new MDU slot}" "$CATALOG_OUT" <<'PY'
   from pathlib import Path
   import hashlib
   import json
   import shutil
   import sys

   bundle, dist, slot, out = map(Path, sys.argv[1:])
   if not slot.is_absolute():
       raise SystemExit("HOPE_DEPLOY_SLOT must be an absolute MDU path")

   def digest(path):
       return hashlib.sha256(path.read_bytes()).hexdigest()

   manifest = json.loads((bundle.parent / "manifest.json").read_text())
   package, = manifest["packages"]
   model = package["model"]
   if model != "model137000" or package["variant"] != bundle.name:
       raise SystemExit("Expected the FT48 release bundle")
   assets = package["assets"]
   for name, asset in assets.items():
       if digest(bundle.parent / asset["path"]) != asset["sha256"]:
           raise SystemExit(f"Release SHA mismatch: {name}")

   policy_files = ("policy/exported/policy.onnx", "policy/params/deploy.yaml")
   if any(digest(dist / path) != assets[key]["sha256"]
          for path, key in zip(policy_files, ("policy", "deploy"))):
       raise SystemExit("Build the ARM64 Runner package with FT48 policy files")
   marker = dist / "receive_only.policy_sha256"
   if marker.read_text().strip() != assets["policy"]["sha256"]:
       raise SystemExit("Runner package has an incorrect receive-only marker")
   runner = dist / "a3_deploy_onnx_ref_pingpong"
   with runner.open("rb") as stream:
       header = stream.read(20)
   if header[:4] != b"\x7fELF" or header[4:6] != b"\x02\x01" or header[18:20] != b"\xb7\x00":
       raise SystemExit("Expected an AArch64 Runner binary")

   launcher = dist / "run_a3_pingpong.sh"
   shutil.copyfile(bundle.parent / assets["launcher"]["path"], launcher)
   launcher.chmod(0o755)
   # Lifecycle reads the canonical filename for the packaged runtime.
   runtime = "config/a3_runtime_config.pingpong.hitter_pingpong.yaml"
   shutil.copyfile(dist / "config/a3_runtime_config.pingpong.hitter_pingpong.rockchip.yaml", dist / runtime)

   identity = {
       "policy_sha256": assets["policy"]["sha256"],
       "deploy_sha256": assets["deploy"]["sha256"],
       "receive_only": True,
       "required_ball_model": "ppq004",
   }
   planner = "/var/lib/hope-lifecycle/policy-models/model137000.json"
   tracked = (*policy_files, runner.name, launcher.name, marker.name, runtime,
              "config/a3_aimrt_config.pingpong_ros2body.yaml",
              "tools/grip.py", "tools/gripper_profiles.json", "tools/a3p_gripper_bridge.py")
   entries = {
       "hdu": {**identity, "planner_profile": planner, "files": {planner: assets["planner"]["sha256"]}},
       "mdu": {**identity, "deployment": str(slot),
               "files": {str(slot / path): digest(dist / path) for path in tracked}},
   }
   for board, entry in entries.items():
       path = out / f"{board}-catalog.json"
       path.write_text(json.dumps({"version": 1, "models": {model: entry}}, indent=2) + "\n")
       print(path)
   PY
   ```

3. 按[槽位部署步骤](deploy_and_gate3.md#6-cross-build-and-stage-a-hardware-package)将完整构建目录传到 MDU 的 `HOPE_DEPLOY_SLOT`。将 `$FT48_ROOT/planner/model137000.json` 和 `hdu-catalog.json` 传到 HDU，将 `mdu-catalog.json` 传到 MDU。按实际设备的运行账户和目录权限安装。下表是首次安装的目标路径，已有 catalog 的机器先备份，并将新模型条目合入原 catalog。

   | 板卡 | 策略目录（`POLICY_ROOT`） | 安装内容 |
   | --- | --- | --- |
   | HDU | `/var/lib/hope-lifecycle/policy-models` | `model137000.json`，以及以 `catalog.json` 保存的 `hdu-catalog.json` |
   | MDU | `/agibot/hope-policy-models` | 以 `catalog.json` 保存的 `mdu-catalog.json`，其中 deployment 指向本板安装的完整 ARM64 槽位 |

   HDU 的 operations 安装包含 catalog helper。在首次安装的 MDU，从同一版本的 `foxglove/a3/` 目录复制以下模块。确保各板运行账户可读取 catalog 和安装文件，并可在策略目录写入 `selected.json`。

   ```bash
   sudo install -d -o root -g root -m 0755 /usr/local/lib/hope-foxglove
   sudo install -o root -g root -m 0644 hope_policy_models.py hope_field_assets.py \
     /usr/local/lib/hope-foxglove/
   ```

4. 保持 HOPE 为 `STOPPED`。首次安装时，Foxglove 保存模型前需要读取两块板的现有选择。用每块板的运行账户设置上表相应的 `POLICY_ROOT` 并运行如下命令。helper 核对条目及文件摘要后写入 `selected.json`。两个回执应显示 `model137000`、相同的 `policy_sha256` 和 `deploy_sha256`，以及相应的 `planner_profile` 或 `deployment` 路径。

   ```bash
   printf '%s\n' '{"op":"select_policy_model","model":"model137000"}' |
     python3 /usr/local/lib/hope-foxglove/hope_policy_models.py --root "${POLICY_ROOT:?set the board policy root}"
   cat "$POLICY_ROOT/selected.json"
   ```

5. 在 Foxglove 选择 **FT48 137000 · 仅接球** 和 **PPQ004**。保持 STOPPED，选择本次场地的 P1/P2、夹爪、标定和[动捕协议](foxglove_mocap_setup.md)，再执行受管动捕连接。核对采集端启动时收到 `HOPE_PACKETIZER_PROFILE=model137000`，并核对采集端与 HDU 都回读 PPQ004。安装验收记录须包含两个 board catalog 的回读、Runner 路径和文件摘要。现场数据与运动验收按下节另行签收。

## 每次到场

| 检查 | 通过条件 |
| --- | --- |
| ☐ 身份与网络 | 核对物理机器人、HDU/MDU、采集机和动捕服务器的实际地址、往返网口及 SSH 指纹。Linux 直连有线时可运行下方检查。经路由器或使用 Mac 受限隧道时按实际拓扑核对。 |
| ☐ 时间 | HDU chrony 有选中上游、Leap Normal，达到现场 offset 阈值。Linux Laptop 或 Mac 采集 guest 验证实际授时源；MDU 检查 PTP 状态、偏差与连续消息时间。动捕发送端和采集端时间戳递增。 |
| ☐ 配置与动捕 | STOPPED 时在 Console 回读本次机器人、profile、地址、revision、模型/PPQ004、P1/P2、动捕类型和单位。确认 runtime 已应用该版本。采集端观察实际球和所选骨盆，HDU 观察连续的 base、TF，以及有合格来球时的 flight packet。 |
| ☐ FT48 站位与 Planner | 机器人站在球台边缘后方 0.58 m。Planner 回读显示 `ball_y_filter` 已关闭，否则需要迈步的远球会被丢掉。仿真成绩不能直接用于真机，每台机器人、每个场地都要在有人值守时调整 Planner 参数。记录实际使用的 `hit_speed_scale` 和 `flight_time_s`，重启后再次核对，因为机器人上保存的值会覆盖默认值。[调整方法](../../hope_training/supermimic_hope/docs/SUPERMIMIC_V1.0_ZH.md#21-真机上调整-planner-参数) |
| ☐ UI 与就绪 | 当前 Foxglove 窗口载入正确扩展、三视图和实时遥测。依赖骨盆的 Ready/Serve 要有同一 Runner boot 的新鲜安全回执、有效 base 和 TF。缺失时看对应输入及阻塞原因。 |
| ☐ 受管启动 | 三端 preflight 分别返回 `LAPTOP_LOG_COLLECTOR_READY`、`HDU_READY`、`MDU_READY`。Laptop 回执只检查日志收集前提。现场允许启动且有可靠支撑时调用 START，等 lifecycle 完成，确认 Runner 新鲜 PASSIVE、session 一致、tick/关节/IMU 更新、实际 PID/加载槽位和策略摘要正确。 |
| ☐ 短录制与回放 | 在获准会话中 Record ON，采集可见球和骨盆，Record OFF，等待收尾后 Collect。核对 `real_logs/<session>/` 下 Laptop、HDU、MDU 属于同一 session 和本次 recording ID，在受管流程收集前先确认机器人有支撑，若使用 KILL ALL & COLLECT，等会话完成退出。到各设备的 `recordings/<recording-id>/capture/` 下检查 Laptop/HDU 的 `ros_raw/` 和 MDU 的 `body_raw/` 及全部 AimRT MCAP 分片。在 Jazzy 内用 `ros2 bag info` 查看 ROS bag 目录和各 MDU 文件。检查 MCAP、时长、所需 topic 及非零消息数，在 Foxglove 回放同一段，确认球、骨盆和机器人状态随时间变化。 |

Linux 直连检查使用本场地实测值设置 `IFACE`、`LAPTOP_IP`、`HDU_IP` 和 `MDU_IP`，在仓库根目录执行。脚本会核对物理链路、四向 SSH 和 HDU 的两个 WebSocket 握手。

```bash
python3 foxglove/laptop/check_wired_connection.py --interface "$IFACE" --laptop "$LAPTOP_IP" --hdu "$HDU_IP" --mdu "$MDU_IP"
```

在记录电脑上，将 `SESSION_ID` 设为刚结束的会话，从本次 checkout 核对分段。Mac 在采集 guest 的源码目录检查文件，`ros2 bag info` 在能访问这些文件的 Jazzy 容器内运行。

```bash
root="real_logs/${SESSION_ID:?set SESSION_ID}"
find "$root/laptop" "$root/hdu" -type d -name ros_raw -exec ros2 bag info '{}' \;
find "$root/mdu" -path '*/capture/body_raw/*' -type f -name '*.mcap' -exec ros2 bag info '{}' \;
```

每项填写 `PASS / FAIL / NOT_PROVEN / N/A（原因）`，保留对应的机器、boot/session/recording ID 和日志。安装、启动到 PASSIVE、录制回放和有人值守的实际运动/接球分别签收。
