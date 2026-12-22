# SuperMimic for HOPE

**FT48 137000 (1.0) and FT166 196000 · dongc1**

SuperMimic trains the A3 robot's four-stroke table-tennis policy on MuJoCo-Warp and PyTorch, without Isaac. It is based
on SuperMimic ([arXiv 2610.28480](https://arxiv.org/abs/2610.28480)); see [licenses](licenses/).

SuperMimic 使用 MuJoCo-Warp 和 PyTorch 训练 A3 机器人的四种乒乓球击球动作，不需要 Isaac。

**The results are from simulation. On the real robot, you need to tune the Planner.**
**这些成绩来自仿真；在真机上使用时，需要调整 Planner 参数。**

| | English | 中文 |
| --- | --- | --- |
| Use, train, test / 使用、训练、测试 | [User guide](docs/SUPERMIMIC_V1.0_EN.md) | [使用指南](docs/SUPERMIMIC_V1.0_ZH.md) |
| Newer policy ft166_196000 / 新策略 ft166_196000 | [Download, deploy, fine-tuning order](docs/FT166_196000_EN.md) | [下载、部署、微调顺序](docs/FT166_196000_ZH.md) |

| Policy / 策略 | Deployment / 部署 | Git LFS checkpoint / 训练权重 | Recipe / 训练配置 |
| --- | --- | --- | --- |
| FT48 | [ft48_137000](../../a3_deploy/a3_deploy_example/models/foxglove_policies/model137000/ft48_137000/) | [model_137000.pt](models/ft48_137000/model_137000.pt) | [train_ft48.sh](train_ft48.sh) · [settings](configs/ft48_137000.json) |
| FT166 | [ft166_196000](../../a3_deploy/a3_deploy_example/models/foxglove_policies/model196000/ft166_196000/) | [model_196000.pt](models/ft166_196000/model_196000.pt) | [train_ft166.sh](train_ft166.sh) · [settings](configs/ft166_196000.json) · [fine-tuning history](configs/ft166_lineage.json) |

Both use a nominal station 0.58 m behind the edge. Check that distance in Gate3. Run `git lfs install` before cloning and `git lfs pull` in an existing checkout. To resume FT166, use the released checkpoint. `max_iterations` counts from the start of training. Only reproducing earlier stages requires the files excluded by [the LFS configuration](../../.lfsconfig).

两种策略的标称站位均为球台边缘后方 0.58 m，请在 Gate3 中核对。克隆前运行 `git lfs install`，已有仓库运行 `git lfs pull`。继续训练 FT166 可直接加载发布的权重，`max_iterations` 为累计迭代次数。仅在复现早期微调步骤时，才需在仓库根目录执行以下命令。

```bash
git lfs pull --include="hope_training/supermimic_hope/lineage/**" --exclude=""
```

### Verify and resume FT166 / 校验并继续训练 FT166

From this directory in the [training environment](docs/SUPERMIMIC_V1.0_EN.md#31-environment), check the policy against the released checkpoint. The second command starts fine-tuning for 3,000 more iterations. Use [the lineage tool](tools/lineage.py) with no arguments to list the 12 stages and check their inputs.

在此目录下使用[训练环境](docs/SUPERMIMIC_V1.0_ZH.md)执行第一条命令，校验 ONNX 和发布的训练权重。第二条命令继续训练 3,000 次迭代。运行 `python tools/lineage.py` 可查看 12 个微调步骤并检查依赖文件。

```bash
python tools/check_gate3_bundle.py models/ft166_196000/policy models/ft166_196000/model_196000.pt
CUDA_VISIBLE_DEVICES=0 ./train_ft166.sh run_name=my_finetune resume=models/ft166_196000/model_196000.pt max_iterations=199000
```

The [FT166 recipe](train_ft166.sh) uses the [jamclip4 question bank](assets/general_questions_v1_g1234_urdf2_home058_split034_steady1_twist095_straight_jamclip4.npz). For closed-loop tests use the [0.58 m scenarios](docs/FT166_196000_EN.md#5-gate3-tests) and select the same model directory at build and run time.
FT166 使用 jamclip4 题库。闭环测试时请使用 0.58 m 站位场景，并确保构建和运行时使用相同的模型目录。

## Tilt in training and deployment

In [`FourStrokeTask.frame`](supermimic_hope/core/task.py), each 110-value frame uses the simulated mocap orientation for both projected gravity `[96:99]` and heading `[99:101]`. A delayed or held pose affects both. Angular velocity `[0:3]` stays live. The FT166 recipe samples 0–5 ticks of delay (0–100 ms at 50 Hz) and simulates dropouts of 0.06–1 s.

With the FT166 field launcher stopped, select [Setup → Body tilt → Pelvis IMU](../../foxglove/extensions/hope-a3-console/README.md#body-tilt) for the next START. This changes the native Runner's roll and pitch source while preserving mocap position and yaw and the 10 × 110 input shape. The training recipe has no matching switch. Treat the difference in tilt timing during mocap delay and dropout as a deployment change to validate.

训练时重力投影与朝向共用模拟动捕姿态，延迟和丢帧会同时影响两者，角速度保持实时。FT166 现场启动器的 **Pelvis IMU** 选项仅在下次启动 Runner 时切换横滚角和俯仰角来源，位置和偏航角仍来自动捕。训练配置没有对应开关，需验证延迟和丢帧时的差异。

The landing-window evaluation below uses a separate frozen FT89 policy.
下文的落点窗口评估单独使用冻结的 FT89 策略。

---

# Landing-window teacher and training objective

The teacher fits a four-stroke arm trajectory against the sensitivity of the return landing point to incoming timing errors. The training entry point reuses the same objective. The evaluated robot policy is the frozen FT89 export.

Start with [the cost and its inputs](docs/landing_window_ik.md), [timing validation](docs/landing_window_validation.md) and [the frozen FT89 comparison](docs/fixed_ft89_recovery.md). The teacher samples and mesh calibration are in `assets/landing_window/`. Run `python -m pytest tests/test_window_ik.py` here with compatible NumPy, PyTorch, SciPy and pytest installations plus the dependencies in `requirements.txt`.

For the full recorded-clip and direct-bank evaluations, supply the data listed in [replay_inputs.json](replay_inputs.json). The paths are relative to the root of the original dongc1/nohope checkout at commit `134ff16b86b33cd9db2ab482b5c8e61a35a1ce4a`. Fetch the Git LFS contents in that checkout. Pass the four-stroke asset folder to `--assets` and the steady1 question bank to the direct-window scripts. The manifest gives the unpacked content sizes and SHA-256 values. The validation documents give the evaluation commands.
