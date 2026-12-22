# SuperMimic for HOPE · 1.0

**Version 1.0 · Policy ft48_137000 · Author: dongc1**

SuperMimic trains the A3 robot's four-stroke table-tennis policy on MuJoCo-Warp and PyTorch, without Isaac. It is based
on SuperMimic ([arXiv 2610.28480](https://arxiv.org/abs/2610.28480)); see [licenses](licenses/).

SuperMimic 使用 MuJoCo-Warp 和 PyTorch 训练 A3 机器人的四种乒乓球击球动作，不需要 Isaac。

**The results are from simulation. On the real robot, you need to tune the Planner.**
**这些成绩来自仿真；在真机上使用时，需要调整 Planner 参数。**

| | English | 中文 |
| --- | --- | --- |
| Use, train, test / 使用、训练、测试 | [User guide](docs/SUPERMIMIC_V1.0_EN.md) | [使用指南](docs/SUPERMIMIC_V1.0_ZH.md) |
| Newer policy ft224_209000 / 新策略 ft224_209000 | [Download, deploy, fine-tuning order](docs/FT224_209000_EN.md) | [下载、部署、微调顺序](docs/FT224_209000_ZH.md) |

- **Deployment files / 部署文件:** [`model137000/ft48_137000`](../../a3_deploy/a3_deploy_example/models/foxglove_policies/model137000/ft48_137000)
- **Checkpoint and policy files / 训练权重和策略文件:** [`models/ft48_137000`](models/ft48_137000) (`model_137000.pt` in Git LFS)
- **Training / 训练:** [`train_ft48.sh`](train_ft48.sh), [`configs/ft48_137000.json`](configs/ft48_137000.json)
- **ft224_209000:** [`model209000/ft224_209000`](../../a3_deploy/a3_deploy_example/models/foxglove_policies/model209000/ft224_209000),
  [`models/ft224_209000`](models/ft224_209000), [`train_ft224.sh`](train_ft224.sh), [`configs/ft224_lineage.json`](configs/ft224_lineage.json)
- **Robot position / 机器人站位:** 0.58 m behind the table edge / 球台边缘后方 0.58 m

The landing-window work below is separate and is not part of the 1.0 policy.
下面的 landing-window 是独立的工作，不属于 1.0 策略。

---

# Landing-window teacher and training objective

The teacher fits a four-stroke arm trajectory against the sensitivity of the return landing point to incoming timing errors. The training entry point reuses the same objective. The evaluated robot policy is the frozen FT89 export.

Start with [the cost and its inputs](docs/landing_window_ik.md), [timing validation](docs/landing_window_validation.md) and [the frozen FT89 comparison](docs/fixed_ft89_recovery.md). The teacher samples and mesh calibration are in `assets/landing_window/`. Run `python -m pytest tests/test_window_ik.py` here with compatible NumPy, PyTorch, SciPy and pytest installations plus the dependencies in `requirements.txt`.

For the full recorded-clip and direct-bank evaluations, supply the data listed in [replay_inputs.json](replay_inputs.json). The paths are relative to the root of the original dongc1/nohope checkout at commit `134ff16b86b33cd9db2ab482b5c8e61a35a1ce4a`. Fetch the Git LFS contents in that checkout. Pass the four-stroke asset folder to `--assets` and the steady1 question bank to the direct-window scripts. The manifest gives the unpacked content sizes and SHA-256 values. The validation documents give the evaluation commands.
