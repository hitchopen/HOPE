# HOPE 现场装机与验收清单

适用于使用 Foxglove 的 A3 现场系统。首次装机先完成[现场电脑 setup](#电脑首次安装)，再依次配置[机器人 HDU 和 MDU](#机器人首次安装)。已装好的机器直接使用[每次到场 checklist](#每次到场)。换机器人、换板、重刷 BSP 或更换采集电脑时，重做对应设备的首次验收。

## 先取同一版源码

在现场电脑的新目录克隆。Mac 桌面和桥接虚拟机都取同一提交。已有现场 checkout 可继续保留。

```sh
git clone --branch main --single-branch https://github.com/hitchopen/HOPE.git HOPE-field
cd HOPE-field
# 验证尚待合入的现场版本时，另行执行以下两行。
# git fetch origin refs/pull/128/head
# git switch --detach FETCH_HEAD
git rev-parse HEAD
git status --short
```

记录当前检出的提交和本地差异。下面的 FT48 137000 和 FT89 159000 都是 PPQ004 仅接球选项。实际使用哪一个，以本机 HDU、MDU 的选中项及文件 SHA-256 回读为准。

此版配套 Console 为 `2.2.0-beta.10.field.18`。12 月 1 日现场电脑的已安装扩展与发布包匹配。当天部署回执中，HDU 和 MDU 都列出 FT48、FT89，并选中 FT48。换机时重新读两端 catalog、核对实际 Runner 摘要和 UI，不照搬该日选中项。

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

在 Foxglove 选择 `ws://127.0.0.1:8767`。核对当前窗口的 Console 版本、布局、持续更新的 `/hope/live/telemetry`、实际关节与三视图模型。现场版使用 `field_three_view.json`。如果只有桌和骨盆，分别检查布局、数据源和 MDU 关节反馈。球状态的本机配对见球状态指南。[Console 安装包](../../foxglove/extensions/hope-a3-console/hopeopen.hope-a3-console-2.2.0-beta.10.field.18.foxe) · [现场布局](../../foxglove/layouts/field_three_view.json) · [球状态与配对](laptop_ball_states.md)

## 机器人首次安装

准备本机型的厂商 BSP/SDK、Rockchip sysroot、经核准的现场部署包和标定。11 月 30 日的 HDU 更新工具从同机归档读取 machine-specific manifest、original 和 candidate 文件，校验两块板身份及 STOPPED。它针对已有安装；空白板按下述首次安装流程初始化。[HDU 更新归档要求](../../research/return_planner/20261130-spin/deployment/README.md)

先记录两块板的机型/BSP、架构、boot ID、SSH 指纹、网口和旧部署位置。保存现有配置、unit/drop-in、二进制和策略摘要及回退副本。需要切换服务或部署包时，在有人值守、机器人有可靠物理支撑、实体急停可用的 STOPPED 维护窗口操作。

**HDU（控制与规划）**

- [ ] 配置现场网络及 DDS peers、HDU 的 chrony 上游和对本次 Laptop 的授时 ACL。核对 HDU→MDU 内部 PTP 链路，按 BSP 选择标准或 guarded 校时流程。[时钟基线](clock_baseline_installation.md) · [guarded BSP](guarded_clock_calibration.md)
- [ ] 安装原生 Jazzy 与匹配的消息、Planner、bringup、transport relay、monitor、bridge、现场 helper、身份/配置回读和校时服务。设置 `HOPE_HDU_OVERLAY` 指向已安装的 overlay，再核对 `ros2 pkg prefix hope_msgs`、`ros2 pkg prefix hope_planner_cpp` 及消息接口。
- [ ] 检查 `systemctl cat hope-lifecycle-supervisor.service`、当前 PID 和有效 drop-in。本版本随附的 unit 启动 `hope-operations`。已有机器人沿用其匹配的控制栈，只保留一个控制 owner。空白 HDU 先按[首次初始化 reference owner](foxglove_lifecycle.md#first-install-only-initialize-the-reference-owner)建立状态目录和硬件锁，再按手册分别 stage、activate 并验收。安装 Mac 接管需要匹配的身份模块、supervisor 和受限 helper。[HDU 安装与回退](../../foxglove/a3/native/README.md#installation-and-qualification) · [逐机安装与验收](new_robot_commissioning.md)
- [ ] 在所选 HDU 安装对应的 Planner profile 与策略 catalog，保留本机地址、账号、标定和原 unit/drop-in。HDU 的 `/var/lib/hope-lifecycle/policy-models/catalog.json` 和 MDU 的 `/agibot/hope-policy-models/catalog.json` 各自引用本板的安装文件，必须使用发布包中对应板卡的条目。用下列只读命令核对所选模型、文件摘要及 Planner 路径。将结果与 MDU 对照。

```bash
cat /var/lib/hope-lifecycle/policy-models/selected.json
python3 /usr/local/lib/hope-foxglove/hope_policy_models.py --root /var/lib/hope-lifecycle/policy-models --field planner_profile
```

**MDU（HAL 与 Runner）**

- [ ] 从对应 BSP 的 sysroot 构建 Rockchip ARM64 完整运行包，先放入新的版本目录。包内 `logs/` 应对运行账户可写。安装前核对本机硬件型号与 helper 支持的型号、厂商 SDK/库、HAL、ELink scheduler、夹爪资产和权限。匹配当前机型的 helper/sudoers 后，确认运行账户可写日志。仓库通用 MDU helper 校验 `/agibot/data/info/model` 为 `A3_T3D0`；P1D0 等其他 BSP 需使用已审核的对应 helper/ELink 配置。保留旧槽位。[构建与槽位部署](deploy_and_gate3.md) · [机型、夹爪和依赖核对](new_robot_commissioning.md)
- [ ] 在两端安装本次模型的匹配条目。当前接球 catalog 使用 `receive_only=true`、`required_ball_model=ppq004`，且没有 Serve CSV。MDU 槽位要包含 ARM Runner、launcher、配置、ONNX、deploy YAML 和所需资源。FT48/FT89 分别有独立的 Planner 和 Laptop packetizer 配置。只在 STOPPED 选择 catalog 中可用的模型。下列命令应输出同一模型和具体部署路径。在该路径核对 `file a3_deploy_onnx_ref_pingpong`、`sha256sum policy/exported/policy.onnx policy/params/deploy.yaml` 与发布 manifest。输出 `NONE` 或缺任一资产时，先补齐 catalog 与安装文件。[FT48 manifest](../../a3_deploy/a3_deploy_example/models/foxglove_policies/model137000/manifest.json) · [FT89 manifest](../../a3_deploy/a3_deploy_example/models/foxglove_policies/model159000/manifest.json)

```bash
cat /agibot/hope-policy-models/selected.json
python3 /usr/local/lib/hope-foxglove/hope_policy_models.py --root /agibot/hope-policy-models --field deployment
```

- [ ] 分别验证 HDU 与 MDU 的 PTP 进程、唯一时钟 owner、偏差和跨板消息时间。维护窗口内按机型要求验证重启后的网络、服务、时钟和选择持久性。在新机上记录本次结果。[新机 commissioning](new_robot_commissioning.md)

**安装文件复核**。FT48 的源码目录是 `model137000/ft48_137000`，FT89 是 `model159000/ft89_159000`。从现场电脑的仓库根目录核对两个 manifest 列出的全部文件及 receive-only 标记。把选中变体的 `policy/`、launcher 和对应的 Planner profile 与目标机部署回执逐项比对。完整 ARM 包还包括匹配的运行库、配置、Runner 和该机型需要的资源。

```bash
python3 - <<'CHECK'
from pathlib import Path
import hashlib
import json

root = Path("a3_deploy/a3_deploy_example/models/foxglove_policies")
for model in ("model137000", "model159000"):
    folder = root / model
    package, = json.loads((folder / "manifest.json").read_text())["packages"]
    for name, asset in package["assets"].items():
        digest = hashlib.sha256((folder / asset["path"]).read_bytes()).hexdigest()
        if digest != asset["sha256"]:
            raise SystemExit(f"{model} {name}: SHA mismatch")
        print(model, name, digest)
    expected = package["assets"]["policy"]["sha256"]
    marker = folder / package["variant"] / "receive_only.policy_sha256"
    if marker.read_text().strip() != expected:
        raise SystemExit(f"{model}: receive-only marker mismatch")
CHECK
```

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
