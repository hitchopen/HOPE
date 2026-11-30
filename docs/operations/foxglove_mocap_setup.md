# Foxglove 动捕系统选择

当前 Console 提供三个动捕选项：无动捕、Motive（NatNet）、
青瞳 / CMTracker（VRPN）。后两者输出相同的 HOPE topics，但每次只能启动一套。
地址、单位、资产导入不同，不能靠看到 `/poses` 自动判断来源。

## 操作

1. 在 STOPPED 的 Console 核对目标机器人和采集机 profile。在动捕设置中选择 Motive/NatNet 或青瞳/VRPN。填写该协议的真实地址、网卡或端口；VRPN 还要核对 m/mm、P1/P2 和裤子版本。
2. 确认配置。分别检查已保存的 revision 和运行时回读。用 Console 的动捕连接/重连操作应用到本次采集机。受管 helper 核实接收器归属，生成本机配置回执；如提示其他机器拥有接收器，核对显示的目标和原会话。
3. 从选中后端分别核对源帧、球、骨盆和时钟，再查 HDU base/TF。首次设置 VRPN 时按下节确定世界坐标，再确认配置。采集和 `START SYSTEM` 分别验收。仅运行无动捕模式时，本次接球输入标为未验证。[现场 setup/checklist](field_setup_checklist.md)

## Motive / NatNet

- 导入 pelvis 对齐的 `.motive` 资产，保持其原点和轴向。
- 刚体命名 `UCB_P1` / `UCB_P2`，球名 `Ball`；Streaming Up Axis 为 Z。
- 开启 NatNet Rigid Bodies；Labeled Markers 用于实时可见点数审计。
- 启动现有 `optitrack_hope_bridge.launch.py` / `motive_live` 链路与 marker
  monitor。原有 Motive 场地配置继续适用，不能用于推断青瞳场地坐标。
- 原有 NatNet unicast/multicast、端口和网卡设置仍按该链路的配置进行；
  Foxglove 的协议选项不修改 Motive 软件。

## 青瞳 / CMTracker / VRPN

- 按实物选择 V2（10 点）或 V4（17 孔壳体，每侧 12 个贴纸），导入
  `hope_ws/src/hope_bringup/config/pants_profiles/a3_<v2或v4>_<P1或P2>_ground_truth.json`。
  详细坐标约定见 [裤子与 CMTracker 设置](vrpn_pants_profiles.md)。
- 名称仍为 `UCB_P1` / `UCB_P2` 与 `Ball`。保留 pelvis_link 原点及
  X前/Y左/Z上轴向，核对服务器输出单位。毫米流乘 0.001，米流乘 1.0。
- 启动 `avatar_pro_hope_bridge.launch.py`，不启动 NatNet 或其 marker monitor。
  VRPN 不提供在线贴纸点数或 ModelDef，界面显示 `POSE ONLY` / `N/A`。
- 接收端核对 Foxglove 原子快照中的系统、地址、端口和单位。选择错误、参数
  不匹配或快照超过 3 秒未更新时停止转发，等待修正并重启。
- 默认世界坐标未确认，base 输出 valid=0，flight packetizer 关闭。
  核对 VRPN 世界为右手系、Z 向上、桌面 z=0、桌长 x=[0,2.74]、
  桌宽 y=[-1.525,0] 后，在 Console 勾选世界坐标确认并保存。
  机器人唯一配置源保存 `vrpn_world_frame_confirmed`；不再使用本机环境文件确认。
  此确认还会开启 flight packetizer。更换动捕设置后需重新检查和确认。
  骨盆原点／轴向不再单独设确认开关，接收链路继续校验所选资产及哈希。
  P1 / P2 仅标识裤子刚体；按所选刚体实际桌端自动旋转机器人、球和姿态，
  在新会话中锁定统一策略坐标。跨端须停止并重新启动以重建 HOME，不能热切换。

## 更新与旧配置

需配套更新 Console、HDU `hope_lifecycle_core.py` / `hope_lifecycle_supervisor.py`、
Laptop `hope-lifecycle` / `hope-laptop-container-runtime` 及重建 `hope_bringup`。
VRPN 需要 `vrpn_mocap`；完整球数据链还需 `hope_planner_cpp` / `hope_msgs`。

schema 1–4 保留网络地址、桌边、夹爪和已存在的裤子配置；新增动捕系统默认
**无动捕**，要求操作者明确选择。旧 `motive_ip` 曾被用来填 VRPN 地址，不能据此
自动推断协议或搬入 VRPN 字段。本版 CONFIRM CONFIG 原子写入 schema 8 并增加
revision。只替换扩展而未更新 supervisor 会导致新配置请求被旧服务拒绝。

## 本次验证与安装（2026-10-15）

配置/启动分支等 55 项 Python 测试、2 项隔离 ROS 回调测试、11 项前端与命令
参数测试通过；lint、生产构建、`hope_bringup` 构建通过。本机已安装 Console
1.8.15，HDU 已更新两个 lifecycle Python 文件。回读为 STOPPED、revision 37、
V2、new_20261015，新增来源为 none；原配置文件保留，首次确认时写入 schema 5。
此次未启动 HAL、Elink、Runner 或真实动捕接收端，也未验证现场流。

扩展检查 `test_foxglove_assets.py` 仍有 5 项旧静态断言失败：旧 Motive 专属
界面文案、旧发球按钮文本、hybrid-lower 参数、Ultra ELink 路径和历史固定网络
地址。这些断言涉及已有界面/部署变更，本次保留，不能把本次结果表述为全仓测试通过。

可选的只读 `hope-mocap-config-transport.service` 已改为 C++ 可执行文件
`/usr/local/libexec/hope-mocap-config-transport`，用于 HDU 网卡更换后重建
DDS participant。它沿用现场 `network.env`、DDS profile 和已有 peer wrapper，
不固定现场 IP，不改变配置，只转发原始消息，不伪造新鲜心跳。
仅在 STOPPED、有人看护时切换这一项服务；旧 Python 脚本在验证成功后移入
回滚备份，不再部署或启动。按需安装，正常网络不需要启用此服务。
构建、现场 drop-in 保留、隔离测试和回滚步骤见
[原生配置传输部署说明](../../foxglove/README.md#native-mocap-configuration-transport)。
