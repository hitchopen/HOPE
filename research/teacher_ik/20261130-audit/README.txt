HOPE 老师动作 IK 调查复核包
2026-11-30   dongc1/nohope   supersuper_1   134ff16b86b33cd9db2ab482b5c8e61a35a1ce4a

打开随附的 IK调查报告.html 即可阅读。复核脚本使用对应提交的 Python 模块、动作以及题库。大体积训练资产与原始现场记录由原仓库或原采集目录提供。所有运行均为本地离线分析。

复现
在包含该提交完整源码、模型网格、NPZ 和 Git LFS 资源的 checkout 上运行。设 REPO 为 checkout 的绝对路径。当前实测环境使用 CPU、Python 3.11、Torch 2.7.0、MuJoCo 3.8.0；bank_audit.py 单独使用 NumPy。source_manifest.json 的哈希列出核心输入。输出文件名可自选。path_audit.py 默认复用结果文件中的已有实验，从头运行请使用空的新路径。

  python bank_audit.py "$REPO" bank.json
  python cost_audit.py "$REPO" cost.json
  python clip_audit.py "$REPO" clip.json
  python path_audit.py "$REPO" path.json
  python arrival_audit.py "$REPO" path.json arrival.json
  python plateau.py "$REPO" path.json plateau.json
  python qualification.py "$REPO" qualification.json

另有两段 FT89 历史 Gate3，输入是对应 run.json、pp_runner_trace.csv、pp_mujoco_plant.csv 等文件所在的目录。

  python gate_trace.py "$REPO" gate.json real_off=/path/to/off/result real_on=/path/to/on/result

结果口径
• bank.json 含四个动作族的逐行统计、近老师候选和原库的共同合格分母，分位点依次为 50、90、95。关节顺序为腰 yaw/roll/pitch，右肩 pitch/roll/yaw，右肘，右腕 roll/pitch/yaw；clip_adapter 只有右臂七轴。角度单位 rad，速度 rad/s，三列误差是拍心位置 m、拍面法向 deg 和拍速矢量 m/s。
• cost.json 在第一阶段原 IK 中只改变肩 yaw 权重，包含 128 个原始 row id。统计姿态偏差的分母是两种设置都命中同一默认门槛的 124 行。
• clip.json 为原生 50 Hz 四动作族、每族 1,024 条。统计原始老师和适配老师面向同一变化 target 的结果。输入为已准入并通过默认通知时间与手别区域筛选的行。
• path.json 保存固定 row id、共同题池和每组结果。0.30/0.40 s 为指定准备时间。三次插值、nearclip、穿越段、去掉调整关节时钟等实验都用同一批 target。门槛为 3 cm、0.30 m/s、10°，窗口须全部采样点通过。速度按限幅后的角度轨迹求导。tau 指固定骨盆模型的 M qdd + bias，先逐轨迹求十轴最大利用率，再跨 target 求分位点。模型未含驱动器跟踪误差、地面支撑反力和球碰撞动力学。jerk 尖峰含轨迹分段和限位处差分的影响。原版与修订版的 center 门槛使用同一套独立审查值，与原生成脚本默认建库门槛分开。
• arrival.json 把离线入射速度和 target 还原为短段重力弹道，提前或推迟来球。1 ms 查一次球体与真实拍面网格的首次重叠，再检查指定一侧、拍心速度与法向。一行可以几何接触但在首次接触时拍速或法向不对。该实验没有模拟反弹后轨迹与得分。
• plateau.json 单独验证轨迹到达位置软边界时，连续三个采样点角度相同且速度标签仍超过 0.30 rad/s 的行数。
• qualification.json 对题库标签与 FK 独立对照。速度重解后，逐行比较相对原库实际改变的 qdot 与保存的 errors；另每手抽 4,096 行核验实际误差。
• gate.json 记录两组已保存的 Gate3、策略身份、输入日志哈希、挥拍窗口统计。ctrl_ratio 为限幅前命令相对电机控制上限的比率，超 1 表示需求超限。两个运行属于已有政策闭环，无法对应本次各个老师候选。
