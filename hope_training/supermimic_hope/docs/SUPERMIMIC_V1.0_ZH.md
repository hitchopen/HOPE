# SuperMimic 1.0：使用、训练与测试指南

**版本 1.0 · 策略 ft48_137000 · 作者：dongc1** · [English](SUPERMIMIC_V1.0_EN.md)

SuperMimic 用来训练 A3 机器人的四种击球动作：站立正手、站立反手、迈步正手、迈步反手。它先用仿真数据拟合一个可微分的
机器人动力学模型，再通过这个模型反向传播来改进策略。训练只需要 MuJoCo-Warp 和 PyTorch，不需要 Isaac。

> **本文的成绩都是在仿真（simulation）中测得的。在真机上使用时，需要调整 Planner 参数**
> （见[第 2.1 节](#21-真机上调整-planner-参数)）。

除非代码块以 `cd` 开头，所有命令都在仓库根目录运行。

## 1. 这个版本包含什么

| 内容 | 位置 |
| --- | --- |
| **部署包**（ONNX、`deploy.yaml`、Planner 参数、启动脚本） | `a3_deploy/a3_deploy_example/models/foxglove_policies/model137000/ft48_137000/` |
| 同一份策略文件（只有 ONNX 和 `deploy.yaml`） | `hope_training/supermimic_hope/models/ft48_137000/policy/` |
| 训练 checkpoint `model_137000.pt`（188 MB，Git LFS） | `hope_training/supermimic_hope/models/ft48_137000/` |
| 训练脚本 | `hope_training/supermimic_hope/train_ft48.sh` |
| 发布版训练的全部参数 | `hope_training/supermimic_hope/configs/ft48_137000.json` |
| 训练代码 | `hope_training/supermimic_hope/supermimic_hope/core/` |
| Planner 题库（短预告击球） | `hope_training/supermimic_hope/assets/general_questions_v1_g1234_urdf2_home058_split034.npz` |
| 动作片段、手臂适配数据、动作片段题库（Git LFS） | `hope_training/whole_body_tracking/assets/wide_stroke_v26_urdf2_plane058_20261110/` |
| 部署包导出工具（checkpoint 转成部署文件） | `hope_training/supermimic_hope/tools/build_bundle.py` |
| Gate3 场景和分析工具 | `hope_training/supermimic_hope/tools/gate3/` |
| Supergate（离线批量评测） | `hope_training/supermimic_hope/tools/supergate/` |

运行或部署策略不需要训练 checkpoint，只有在它的基础上继续训练时才需要。它包含 actor、平均后的 actor、critic、动力学模型和
优化器状态，SHA-256 是 `1a4d63297d9dec4ebb5cf3673f99985ca06982ed6c39b61bacdb3515b21f40c6`。单独下载：

```bash
git lfs pull --include="hope_training/supermimic_hope/models/ft48_137000/*"
```

### 策略接口

| 项目 | 值 |
| --- | --- |
| Runner ABI | `ball_clock_110_v1`，按 `session_home_v1` 选择正反手 |
| 输入 / 输出 | `obs` [1, 1100]，即 10 帧、每帧 110 维，最旧的在前 / `actions` [1, 31]；50 Hz |
| **机器人站位** | **球台边缘后方 0.58 m**（`x = -0.58`），击球位置在球台边缘（`x = 0`） |
| 相对 HOME 的横向范围 | 正手 -0.92 到 -0.34 m，反手 -0.34 到 +0.64 m |
| 正反手分界 | -0.34 m |
| 左手 | 训练时装有 0.847 kg 夹爪 |
| `policy.onnx` 的 SHA-256 | `95960aadddd527d32b7da25e271ba406838531ac088e0fd417e8dfc5829122d2` |

仿真和真机都要用 0.58 m 站位。仓库的默认 Gate3 场景用的是 -0.50 m，和这个策略训练时的站位不同。

### 本地使用的环境

ft48 的训练和本文中的测试都使用下面的环境。版本号是 2026-12-01 从电脑上读取的。其他版本也可能可以使用，但没有测试过。

**电脑**

| 项目 | 版本 |
| --- | --- |
| 操作系统 | Ubuntu 24.04.5 LTS，内核 6.8.0-149 |
| CPU / 内存 | AMD Ryzen 9 7950X（32 线程）/ 124 GB |
| GPU | 2 张 NVIDIA RTX 4090（每张 24 GB），驱动 580.178.04。每次训练使用一张 GPU。 |
| 容器 | Distrobox 1.8.2.4 和 Podman 4.9.3 |
| Git / Git LFS | 2.43.0 / 3.4.1 |

**三套环境**

| 用途 | 运行位置 | 版本 |
| --- | --- | --- |
| **训练**、评估、导出和单元测试 | Distrobox 容器 `grasping`（镜像 `docker.io/danielmunicio/omnidrones@sha256:825c2da0a5ff581a7009c4f2e0ac44b15e83490242de17b13093f872fe569db2`），Python 位于 `/opt/drone_venv/bin/python` | Ubuntu 22.04.5、Python 3.11.15、PyTorch 2.7.0（CUDA 12.8）、NumPy 1.26.4、SciPy 1.17.1、onnx 1.20.1、TensorBoard 2.20.0、pytest 9.0.2、PyYAML 6.0.3 |
| 训练仿真所需的包 | `~/.local/share/hope-supermimic/deps`（按 `requirements.txt` 安装） | MuJoCo 3.5.0、MuJoCo-Warp 3.5.0.2、Warp 1.12.0、ONNX Runtime 1.23.2、GLFW 2.11.0、wandb 0.25.1 |
| **Gate3** 的编译和运行，以及 Supergate 的编译 | Distrobox 容器 `hope`（镜像 `quay.io/toolbx/ubuntu-toolbox:24.04`） | Ubuntu 24.04.5、ROS 2 Jazzy、GCC 13.3.0、CMake 3.28.3、Python 3.12.3、colcon-core 0.21.3、Eigen 3.4.0、yaml-cpp 0.8.0、AimRT 1.6.0、MuJoCo 3.1.6（Gate3 仿真器）、ONNX Runtime C++ 1.19.2 |
| **Supergate** 评测 | 仓库根目录的 Python 虚拟环境 `.venv`，在 `hope` 容器中运行 | Python 3.12.3、MuJoCo 4.0.1、NumPy 2.5.4、PyYAML 6.0.3 |

- **不要混用环境。** 训练使用 MuJoCo 3.5.0，Supergate 使用 MuJoCo 4.0.1，不要把它们安装在同一个 Python 环境里。
- **容器名称：** Gate3 和 `score.sh` 会查找名为 `hope` 的容器，请按照
  [Distrobox 安装文档](../../../docs/DISTROBOX_SETUP.md)创建。训练不要求容器名为 `grasping`，只要 Python 装有上面的包就可以。
- **训练用的 Python：** `/opt/drone_venv` 是 `grasping` 镜像自带的，已经装好上表中的 Python 包，只需再安装仿真相关的包
  （见[第 3.1 节](#31-环境)）。
- **在这套环境中运行训练命令** 前，先进入容器：

  ```bash
  distrobox enter grasping
  export SUPERMIMIC_PYTHON=/opt/drone_venv/bin/python
  export PATH=/opt/drone_venv/bin:$PATH          # 让本文中的 python 使用这个 Python
  ```

## 2. 直接使用发布的策略

获取文件，然后检查部署包：

```bash
git lfs install
git lfs pull --include="hope_training/whole_body_tracking/assets/wide_stroke_v26_urdf2_plane058_20261110/*"   # 只有训练时需要
export HOPE_ROOT="$(git rev-parse --show-toplevel)"
export HOPE_POLICY_DIR="$HOPE_ROOT/a3_deploy/a3_deploy_example/models/foxglove_policies/model137000/ft48_137000/policy"
sha256sum "$HOPE_POLICY_DIR/exported/policy.onnx"     # 必须是 95960aad...
```

- **仿真：** 先编译一次运行环境，再运行 Gate3（见[第 5 节](#5-gate3)）。
- **真机：** 按照[现场装机与验收清单](../../../docs/operations/field_setup_checklist.md)和
  [部署文档](../../../docs/operations/deploy_and_gate3.md)操作。要安装**整个** `ft48_137000` 目录，不能只拷贝两个策略文件，
  因为目录里还有 Planner 参数和启动脚本。每个文件的 SHA-256 都在 `manifest.json` 里。正式打球前，必须完成清单中的有人值守验收，
  然后按下一节调整 Planner 参数。

### 2.1 真机上调整 Planner 参数

本文的策略和成绩在**仿真（simulation）中有效**。真机的机器人、球、球台、动捕和延迟都和仿真不同，同样的 Planner 参数可能让回球
偏长、偏短或下网。**每台机器人、每个场地都需要调整 Planner 参数。** 没有调参时，不要期待真机达到仿真的回球率。

先确认机器人站在球台边缘后方 0.58 m，并且动捕和时钟都通过了现场验收清单。这些地方的误差不能靠调参解决。然后调整下面的
Planner 参数，默认值在 `planner/model137000.json` 中：

| 参数 | 默认值 | 作用 | 修改方式 |
| --- | --- | --- | --- |
| `hit_speed_scale` | 1.0 | 按比例调整 Planner 要求的球拍速度。回球偏长就调小，偏短就调大，每次只改一点。 | 运行时：`/hope/planner/set_hit_speed_scale` |
| `delta_t_flight` | 0.5 s | Planner 要求的从击球到落台的时间，会影响回球的弧线和速度。 | 运行时：`/hope/planner/set_flight_time` |
| `target_land_x`、`target_land_y` | 2.055、-0.7625 m | Planner 的目标落点 | 复制一份 Planner JSON 给该场地使用。原文件的 SHA-256 记录在 `manifest.json` 中，因此要按现场验收清单，把修改后的文件和对应的 manifest 一起安装，然后完整重启机器人会话 |
| 球的物理参数 | PPQ004 | 预测来球的飞行和弹跳。预测和实际不一致时，需要重新标定，不要用速度比例来掩盖误差。 | [球物理校准](../../../docs/operations/ball_physics_calibration.md) |

前两个参数在 Foxglove Console 里修改最方便，分别是**击球力度 scale** 和**回球飞行时间（秒）**。在 Planner 运行时，也可以使用下面的命令。
这些命令会把参数设为默认值，把数字换成要测试的值：

```bash
ros2 service call /hope/planner/set_hit_speed_scale rcl_interfaces/srv/SetParametersAtomically \
  "{parameters: [{name: scale, value: {type: 3, double_value: 1.0}}]}"
ros2 service call /hope/planner/set_flight_time rcl_interfaces/srv/SetParametersAtomically \
  "{parameters: [{name: flight_time_s, value: {type: 3, double_value: 0.5}}]}"
```

- **仿真和真机使用的 Planner 设置不同。** Gate3 里回球旋转是关闭的，正反手切换的滞后是 0.04 m，并使用通用的发包参数。
  真机上的 ft48 配置会打开回球旋转，滞后为 0，还可以在球过网前就确定击球
  （`hope_ws/src/hope_planner_cpp/config/ft48_137000/model21800_flight_packetizer.yaml`）。这也是真机需要调参的原因之一。
- **每次只改一个参数，** 并且要有人值守。改动前后使用同类来球，并记录结果。
- **参数会保存：** 通过这些服务修改的值会保存在机器人的 `/var/lib/hope-lifecycle/ft48_137000_*.state` 中。
  重启后，它们会覆盖 JSON 里的默认值。请记下每个场地使用的参数。
- **不要调整** `policy.onnx`、`deploy.yaml`、`x_hit`、正反手分界和横向范围，它们是训练好的策略的一部分。
- 更多说明见 [Planner README](../../../hope_ws/src/hope_planner_cpp/README.md#runtime-hit-speed-scale)。

## 3. 训练

### 3.1 环境

具体版本见[本地使用的环境](#本地使用的环境)。按发布版参数训练需要 24 GB 显存。
得到发布版 checkpoint 的最后 6000 次迭代，在一张 RTX 4090 上用了 88 分钟。

仿真相关的包安装在单独的目录里，`train.py` 会自动把这个目录加到 Python 路径，不会影响原来的环境：

```bash
export HOPE_SUPERMIMIC_DEPS="$HOME/.local/share/hope-supermimic/deps"
python -m pip install --no-deps --target "$HOPE_SUPERMIMIC_DEPS" \
  -r hope_training/supermimic_hope/requirements.txt
python -m pip install onnx tensorboard pytest scipy pyyaml
```

如果 Python 的命令不是 `python`，就设置 `SUPERMIMIC_PYTHON`，`train_ft48.sh` 会使用它。例如：
`export SUPERMIMIC_PYTHON=/opt/drone_venv/bin/python`

### 3.2 开始训练

先做一次短测试。它只检查环境是否装好，不代表策略效果：

```bash
cd hope_training/supermimic_hope
CUDA_VISIBLE_DEVICES=0 ./train_ft48.sh run_name=smoke num_envs=256 learn.batch=256 learn.wm_batch=256 \
  buffer_steps=100 wm_only_iterations=5 max_iterations=20 save_interval=10
```

用发布版参数从头训练：

```bash
cd hope_training/supermimic_hope
CUDA_VISIBLE_DEVICES=0 ./train_ft48.sh run_name=my_run max_iterations=40000
```

从已有的 checkpoint 继续训练。`max_iterations` 是最终迭代数，**不是**要增加的迭代数。下面的例子从 137000 训练到 140000：

```bash
cd hope_training/supermimic_hope
CUDA_VISIBLE_DEVICES=0 ./train_ft48.sh run_name=my_finetune \
  resume=models/ft48_137000/model_137000.pt max_iterations=140000
```

可以用 `key=value` 添加任何参数，它会覆盖脚本里的设置。列表用 JSON 格式，例如 `"task.stand_x=[-0.01,0.10]"`。
参数名写错时，程序会直接停止。

结果保存在 `logs/supermimic/<时间>_<run_name>/`，包括 `config.json`、`metrics.jsonl`、`physics_receipt.json`、
`tensorboard/`，以及每 1000 次迭代保存一次的 `model_<N>.pt`。

### 3.3 训练参数

`train_ft48.sh` 改了以下默认参数：

| 参数 | 值 | 作用 |
| --- | --- | --- |
| `num_envs`、`learn.batch` | 4096、2048 | 适合 24 GB 显存 |
| `ema_decay` | 0.999 | 对 actor 权重取平均，导出的就是这个平均后的策略 |
| `task.extra_bank` | v1 题库 | 按 Planner 指令生成的短预告击球 |
| `task.extra_probability` | 0.6 | 60% 的来球取自这个题库 |
| `task.side_bounds` | [-0.68, -0.34, 0.44] | 迈步正手、正反手、迈步反手的分界（m） |
| `task.stand_x` | [-0.01, 0.10] | 起始站位的前后范围（m） |
| `task.feet_slip` | 0.0 | 关闭；打开后，多拍结束时躯干会晃动 |
| `task.direct_rate_zero_at_limit` | false | 使用 ft48 训练时的参考动作（见下文） |

- **训练代码一致：** ft48 之后，main 的训练代码增加了一些选项，默认都是关闭的。只有一处改动例外，它会改变关节限位附近的参考动作。
  `train_ft48.sh` 用 `task.direct_rate_zero_at_limit=false` 关掉了这个改动。关掉之后，让 512 个机器人从相同状态回放
  400 个控制周期，观测、奖励、参考动作和评估指标都和 ft48 当时的训练代码逐位一致。这次没有对比策略更新。另外，ft48 之后
  main 还修改了落点时间的计算，以避免梯度出现无穷大；在这次回放中，落点数值没有变化。
- **ft48 的来源：** 它是分多次微调得到的，不是一次从头训练出来的。最后几次有记录的训练都使用 v1 题库：
  ft39 107000 → ft40 113000 → ft42 119000 → ft44 122000 → ft46 125000 → ft47 131000 → **ft48 137000**。
  ft46 和 ft47 加入了针对短预告来球的参数，ft48 沿用 ft47 的参数，没有改动。**目前还没有测试过用这套参数一次从头训练，
  因此不要期待它能直接复现 ft48。**

## 4. 评估和导出自己的 checkpoint

```bash
cd hope_training/supermimic_hope
CKPT=logs/supermimic/<run>/model_<N>.pt

# 在训练仿真器里统计各类击球的命中率和误差。比较不同 checkpoint 时，评估参数必须相同。
python evaluate.py $CKPT device=cuda:0 num_envs=1024 steps=3000 \
  contact=elliptic handoff=1 plane=0.6 extra=0.6

# 查看动作：生成 play_<N>.mp4；加上 viewer=1 可以打开窗口
python play.py $CKPT device=cuda:0

# 如果击球效果比基准差就报错（退出码 1）。两份评估必须使用相同的参数
python tools/check_hitting.py <自己的 evaluation.json> <基准 evaluation.json>

# 生成两个部署文件，并检查 ONNX 和 checkpoint 是否一致
python tools/build_bundle.py $CKPT bundles/my_policy
```

- **使用平均后的 actor：** `evaluate.py` 和 `build_bundle.py` 默认就是这样。单个 checkpoint 的结果波动很大。
- **`build_bundle.py` 做什么：** 它保留发布版的 Runner 接口和参考动作，只替换 actor。如果历史帧数、网络结构、动作数据或
  正反手分界不同，它会停止。它**不会**检查击球平面和横向范围，所以用其他站位训练的策略，需要使用对应的模板
  （`template=<策略目录>`）。把 ft48 的 checkpoint 放在名为 `2026-11-21_08-01-00_ft48_urgent`
  （原训练目录名）的文件夹里重新导出，`policy.onnx` 和发布版逐字节相同。直接从 `models/ft48_137000/` 导出时，只有记录文件夹名的
  元数据 `run_path` 不同，权重相同。
- **它不生成什么：** `planner/`、启动脚本、`manifest.json` 和 receive-only 标记。先用这两个文件做 Gate3 和 Supergate 测试。
  要安装到机器人上，需要按照[现场装机与验收清单](../../../docs/operations/field_setup_checklist.md)准备完整的发布目录。
  不要替换 `ft48_137000/` 里的文件，否则它们就和 manifest 对不上了。
- **`export.py`：** 只导出不含 Runner 接口的 ONNX，不能直接用来部署。

## 5. Gate3

Gate3 用真实的 Runner 和 Planner 来接仿真中的来球。

### 5.1 编译一次

按照[部署文档](../../../docs/operations/deploy_and_gate3.md)的第 2、3 节，在 `hope` 容器里编译 x86 Runner 包、ROS 工作区和
MuJoCo 仿真器。`HOPE_POLICY_DIR` 使用[第 2 节](#2-直接使用发布的策略)里的值。然后设置路径，并检查 Runner 能否加载策略：

```bash
./run_gate3.sh --configure \
  --runner-dist "$HOPE_ROOT/a3_deploy/a3_deploy_example/dist/a3_deploy_x86_64" \
  --sim-install "$HOPE_ROOT/a3_deploy/A3_MuJoCo_Sim/aimrt_mujoco_sim/cmake-build-gate3-current/install" \
  --hope-ws "$HOPE_ROOT/hope_ws"
./run_gate3.sh --policy-dir "$HOPE_POLICY_DIR" --check      # 最后应显示 POLICY_CHECK_PASS
```

### 5.2 运行测试场景

下面每个场景都设置了 `station_x: -0.58`。场景里没有这一行时，机器人会站在 -0.50 m。

```bash
SCENES=hope_training/supermimic_hope/tools/gate3/scenarios
OUT=$HOME/gate3_ft48                                          # 每个 --output 都必须是新目录

./run_gate3.sh --policy-dir "$HOPE_POLICY_DIR" --scenario $SCENES/fixed-home-station058.yaml --balls 100 --headless --output $OUT/standard
./run_gate3.sh --policy-dir "$HOPE_POLICY_DIR" --scenario $SCENES/steps_station058.yaml      --headless --output $OUT/steps
./run_gate3.sh --policy-dir "$HOPE_POLICY_DIR" --scenario $SCENES/fast_station058.yaml       --headless --output $OUT/fast
./run_gate3.sh --policy-dir "$HOPE_POLICY_DIR" --scenario $SCENES/ball_paths_station058.yaml --headless --output $OUT/paths
```

想看画面，就把 `--headless` 换成 `--viewer`。测试自己的策略时，用 `--policy-dir /absolute/path/to/bundles/my_policy`。
同一时间只能运行一个 Gate3。电脑负载太高会影响结果，测试时不要运行其他占用大量资源的程序。

### 5.3 查看结果

```bash
T=hope_training/supermimic_hope/tools/gate3
python3 $T/summarize.py $OUT/standard $OUT/steps $OUT/fast $OUT/paths   # 触球、合法上台、摔倒
python3 $T/limits.py $OUT/steps $OUT/fast                               # 力矩、关节限位、指令反向
python3 $T/steps.py $OUT/steps                                          # 逐球查看是站立还是迈步
python3 $T/by_serve.py $OUT/paths --kinds $SCENES/ball_paths_station058.json
python3 $T/feet.py $OUT/standard; python3 $T/lean.py $OUT/standard      # 脚部状态和侧倾
```

**统计回球效果时，看 `summarize.py` 的触球数、合法上台数和摔倒次数。这些数字不能代替 Gate3 认证，ft48 也没有通过认证。**
更严格的姿态检查中，有些是为旧的单动作策略写的，ft48 不符合这些要求。所以即使所有来球都成功回球上台，
**`certification_pass=false` 和退出码 1 也是正常的**。不要直接忽略失败项，先看 `console.log` 里的检查结果，
因为其中也可能有真正的问题。

### 5.4 参考结果

以下都是**仿真**成绩。在真机上使用前，需要先[调整 Planner 参数](#21-真机上调整-planner-参数)。

使用发布的 `ft48_137000` 部署包，机器人站在 -0.58 m，每个场景 100 球。“本版本”是 2026-12-01 用本版本的代码测得的；
“早期环境”是 2026-11-21 ft48 训练完成时，用较早的 Runner 和 Planner（main `81e606a0c` 加补丁）测得的。两套环境不同，
对比时请注意。

| 场景 | 本版本：触球 / 合法上台 / 摔倒 | 早期环境：触球 / 合法上台 / 摔倒 |
| --- | --- | --- |
| 标准（`fixed-home-station058`） | 100 / 100 / 0 * | 100 / 100 / 0 |
| 步法（`steps_station058`） | 98 / 96 / 0 | 97 / 97 / 0 |
| 快球（`fast_station058`） | 未测试 | 98 / 88 / 0 |
| 不同来球轨迹（`ball_paths_station058`） | 未测试 | - |

\* 这次测试时，Gate3 的 y 过滤还没有关闭。100 个球都通过了过滤，所以没有影响这次结果。

本版本的步法场景，按击球类型统计。抬脚超过 2 cm 算一次迈步：

| 击球类型 | 球数 | 迈步 | 触球 | 合法上台 |
| --- | --- | --- | --- | --- |
| 站立（正手和反手） | 39 | 0 | 39 | 39 |
| 迈步正手 | 30 | 30 | 28 | 28 |
| 迈步反手 | 31 | 27 | 31 | 29 |

接需要迈步的球时，骨盆会横移约 9 cm。没有算作迈步的 4 个迈步反手，来球位置都是 +0.47 m。这组球平均抬脚 2.0 cm，骨盆横移 8.8 cm。

## 6. Supergate

Supergate 是离线测试，可以一次评测大量来球。它使用自己固定版本的 Planner，所以成绩和 Gate3 不同。同一个部署包每次测试的结果都一样。

> 2026-12-21 检查：分支 `codex/supergate-tools-20261113` 目前不在这个仓库里，所以下面的命令暂时无法执行。部署、训练和 Gate3 都不需要 Supergate。

```bash
# 只需运行一次（在仓库根目录）。Supergate 的源代码来自这个分支：
git fetch origin codex/supergate-tools-20261113

# 只需运行一次。Python 里的 MuJoCo 必须包含 mujoco/mjbatch.h（已测试 4.0.1）
python3 -m venv .venv && .venv/bin/pip install mujoco==4.0.1 numpy pyyaml
PKG=hope_training/supermimic_hope
distrobox enter hope -- $PKG/tools/supergate/assemble.sh $PKG/logs/supergate/tree
.venv/bin/python $PKG/tools/supergate/make_ready_state.py \
  --tree $PKG/logs/supergate/tree --out $PKG/logs/supergate/ready_stand.npz

# 评测部署包（1200 球），再查看它要求的力矩
$PKG/tools/supergate/score.sh "$HOPE_POLICY_DIR" main 12 $PKG/logs/supergate/scores/ft48_main
python3 $PKG/tools/supergate/torque.py $PKG/logs/supergate/scores/ft48_main
```

`assemble.sh` 需要由 `a3_deploy/a3_deploy_example/setup_a3_env.sh` 安装的 ONNX Runtime。先编译 Gate3
（见[第 5.1 节](#51-编译一次)），就会装好。`score.sh` 把机器人放在 -0.58 m，装上夹爪，并使用 ft48 的横向范围和正反手分界。
想让这两个脚本使用其他 Python，可以设置 `SUPERGATE_PYTHON`。

`main` 套件的成绩（2026-12-01）：**980 / 1200 合法上台（81.7%）**，触球 1156 次，没有摔倒，和 2026-11-21 的记录一致。
来球速度超过 4 m/s 时，成功率为 66.7%（覆盖测试中的 324 球）；预告时间少于 0.30 s 时，成功率为 67.7%（378 球）。

## 7. 单元测试

```bash
cd hope_training/supermimic_hope
PYTHONPATH="$HOPE_SUPERMIMIC_DEPS" CUDA_VISIBLE_DEVICES= python -m pytest -q tests
cd ../..
python -m pytest -q a3_deploy/a3_deploy_example/scripts/tests/test_run_gate3.py
```

`tests/test_release.py` 会检查三件事：`train_ft48.sh` 的参数和 `configs/ft48_137000.json` 一致，题库就是发布版的文件，
`build_bundle.py` 会替换整个网络。

## 8. 已知限制

- **电机力矩：** 在 Supergate `main` 中，42.9% 的击球至少有一个电机被要求输出达到或超过上限的力矩。预告时间少于 0.30 s
  时，这个比例是 77%；预告时间不少于 0.36 s 时是 21.8%。仿真器会把力矩限制在上限以内，所以仿真成绩不能证明真机电机能做到。
  真机测试要从较慢的球开始，注意电机负载和温度，并遵守机器人的安全限制。
- **关节限位：** 在 Gate3 步法场景中，腰部横滚关节最多超出硬限位 0.019 rad。整场共有 84 个控制周期有关节超出限位。
- **快球：** 快球和预告时间短的球，是这个策略最弱的部分。
- **Gate3 测试范围：** 本版本没有测试快球和不同来球轨迹场景。
- **认证：** ft48 没有通过 Gate3 认证。
- **站位：** 只测试过 0.58 m 站位。
- **真机：** 本文的成绩都来自仿真。在真机上需要[调整 Planner 参数](#21-真机上调整-planner-参数)，测试时必须有人值守。

## 9. 常见问题

| 问题 | 原因和解决办法 |
| --- | --- |
| Gate3 一个球都不接，`pp_planner_debug.csv` 里显示 `physics_fit_diverged` | Planner 没有加载 `return_physics.yaml`，所以没有重力参数。请使用本版本的 `pp_gate3_rally.sh`，它会加载这个文件。Runner 可能同时显示 `session_home_mismatch`，这也是由同一个问题引起的。 |
| 远球不迈步，`pp_planner_debug.csv` 里显示 `ball_y_filter_observed_outside` | Planner 的场地过滤（`ball_y_filter`，只接桌面 y 在 -1.30 到 -0.554 之间的球）把远球丢掉了。本版本的 Gate3 已关闭这个过滤。真机用的 ft48 Planner 参数（`planner/model137000.json`）也是关闭的，但机器人电脑上已保存的设置优先级更高，需要在机器人上检查。 |
| `setup_a3_env.sh` 下载 ONNX Runtime 1.19.2 失败 | 2026-12-01，在测试电脑上从 GitHub 下载时返回 404。把 Linux x64 版 1.19.2 放到 `a3_deploy/a3_deploy_example/thirdparty/onnxruntime/onnxruntime-linux-x64-1.19.2/`，再运行脚本，就会跳过下载。 |
| 读取 `physical_tuple_bank.npz` 或 `model_137000.pt` 失败，或文件只有 134 字节 | 它还是 Git LFS 指针。运行第 2 节（题库）或第 1 节（checkpoint）的 `git lfs pull` 命令。 |
| 测试时提示 `No module named 'mujoco'` | 设置 `PYTHONPATH="$HOPE_SUPERMIMIC_DEPS"`。 |
| 开始训练时提示 `A3 MJCF changed` | 机器人模型和训练 ft48 时不同。不要跳过这项检查，先验证新模型。 |
| 显存不足 | 减小 `num_envs`、`learn.batch` 和 `buffer_steps`。这样就不再是发布版的训练设置。 |
| Gate3 提示 `another unified Gate3 run owns the simulator` | 还有一个 Gate3 正在运行，等它结束。 |

## 10. 设计记录

本目录里其他带日期的文件记录了各项参数的设计原因，内容基于更早的 checkpoint，有些命令和文件名已经不适用。
请以本指南中的命令为准。
