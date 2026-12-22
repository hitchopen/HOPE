# IK 成本和固定 FT89 的离线对比

旧成本取自已推送的 014e094d09dd。候选在同一老师输入上分别加入按动作族、正负时差校准的水平落点偏差，以及击球后减速和腰部回收代价。所有 Gate 回放均使用原版 FT89。

## 老师动作的落点容错

早打、准点、晚打均合法，且早晚落点相对准点的最差水平偏移不超过 20 cm，记为通过。使用独立的有限球拍网格回放。直接生成的 300 和 400 ms 共用同一批目标。

| 来源 | 目标数 | ±20 ms 旧 → 新 | ±40 ms 旧 → 新 |
|---|---:|---:|---:|
| 录制老师，校准开发集 | 256 | 254 → 255 | 235 → 244 |
| 录制老师，独立样本 | 128 | 127 → 127 | 115 → 122 |
| 直接生成，300 ms | 256 | 152 → 150 | 114 → 127 |
| 直接生成，400 ms | 256 | 190 → 185 | 148 → 160 |

独立 128 球在未拟合的 ±30 ms 下，两版均通过 127 球。256 个开发动作的网格数据用来估计四类动作在各时差的二维偏差，128 个独立目标与开发行无交集。在固定的独立轨迹上，±20 ms 的逐球最差漂移预测绝对误差中位数从 3.94 cm 降至 1.59 cm，±40 ms 从 4.43 cm 降至 2.04 cm。误差统计分别有 127、126 球满足三次网格回球合法且近似模型三次检测到接触。

## 随挥和腰部回收

候选从击球后 40 ms 开始平滑增加代价，在 200 ms 达到全额。逐帧给十个挥拍关节的超额速度计价，并根据当前腰部位置和速度，衡量向前投影 80 ms 后离准备位的距离。下面用同一把尺子给新旧轨迹打分，时间覆盖击球后 40 到 500 ms。

| 来源 | 平均积分代价，旧 → 新 | 腰 pitch 峰值绝对角中位数，旧 → 新 |
|---|---:|---:|
| 独立 128 球 | 0.01723 → 0.01705 | 4.45° → 4.69° |
| 300 ms 直接生成 | 0.06876 → 0.06856 | 12.74° → 12.86° |
| 400 ms 直接生成 | 0.06877 → 0.06862 | 12.06° → 12.20° |

现有老师 IK 的样条修正支撑范围止于 +240 ms。从 +260 到 +500 ms，两版对应的老师关节位置逐项相同。三组的最忙关节归一化峰值速度 P95 也均持平。这个结果不能用来宣称随挥腰部负担已经降低。

## 固定 FT89 的四套 Supergate

复用同一份连续闭环逐球记录。按准点和 ±20 ms 三组核对 ONNX、数据集、起始 READY、模型、配置和仿真库的哈希。每组保留所有发球作为落点达标率分母。下表的腰部计数是一球任一腰部轴在 5 ms 关节采样中超过硬限位和 0.002 rad 容差即计一次。

| Gate | ±20 ms 容错通过 | 准点腰部越限球数 | 早期风险排序 AUC，旧 → 新 |
|---|---:|---:|---:|
| main | 956/1200 | 0 | 无后续越限阳性样本 |
| outer | 317/402 | 129 | 0.562 → 0.957 |
| slow-tail | 52/54 | 0 | 无后续越限阳性样本 |
| mixed-long | 948/1200 | 89 | 0.541 → 0.978 |

风险排序只取实际击球计划时刻后 +40 至 +100 ms 的角度和因果差分速度，标签为 +100 至 +500 ms 的首次腰部越限。剔除已在 +100 ms 之前越限或缺少完整记录的球。outer 有 394 球合格，其中 121 球后续越限；mixed-long 有 1,196 球合格，其中 85 球后续越限。旧评分是原 20 ms 预测余量项，新评分是 80 ms 预测余量项加随挥与回收代价。AUC 衡量随机抽取后来越限与未越限各一球时，评分把越限球排在前面的概率，平分计半。它衡量冻结轨迹上的辨别能力。

FT89 ONNX SHA-256 为 `f81243fecfb7a3c7356a89dce2e8df53b4bfa7b52e1a984c7d2d1cb2c76e4d8f`。本报告只比较老师动作、近似模型与网格差异、原 FT89 轨迹。

## 复现

从 `hope_training/supermimic_hope` 运行。以下命令使用原录制动作资源目录 `ASSETS`、直接生成的 steady1 输入库 `BANK`，以及同一个 FT89 策略目录 `FT89`。报告里的样本分别保存在 `assets/landing_window/clip_recovery_sample.npz` 和 `direct_recovery_sample.npz`。旧样本和新样本共用相同的输入行和随机种子。

```sh
g=tools/supergate
a=assets/landing_window
python "$g/check_window_landing.py" --adapter "$a/clip_sample.npz" --assets "$ASSETS" --offset-ms 20 40 --net-x 1.87 --pairs-out /tmp/fit-pairs.npz
python "$g/fit_mesh_drift.py" /tmp/fit-pairs.npz /tmp/mesh_drift.json
python "$g/build_window_adapter.py" --assets "$ASSETS" --out /tmp/clip.npz --per-family 64 --mesh-drift-calibration "$a/mesh_drift.json" --recovery-weight 1
python "$g/build_direct_window.py" "$BANK" /tmp/direct.npz --assets "$ASSETS" --per-family 64 --aim-xy 2.635 0 --mesh-drift-calibration "$a/mesh_drift.json" --recovery-weight 1
python "$g/check_window_landing.py" --assets "$ASSETS" --adapter /tmp/clip.npz --offset-ms 20 30 40 --net-x 1.87
python "$g/check_window_landing.py" --assets "$ASSETS" --direct-bank "$BANK" --adapter /tmp/direct.npz --notice 0.40 --offset-ms 20 30 40 --net-x 1.95
python "$g/score_recovery_risk.py" "$NOMINAL_OUTER_RUN" "$FT89"
```

独立录制样本用 `--seed 15621 --per-family 32` 生成。腰部风险排序脚本读取带有 5 ms 关节采样的准点回放目录和生成该回放的策略包。它给每球的腰部俯仰和侧倾越限打标签，在同一批球上计算旧、新两版的 AUC。
