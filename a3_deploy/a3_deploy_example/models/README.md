# Receive policies

The four field bundles below are receive-only and require **PPQ004** and live mocap. Each manifest pins the ONNX, deploy parameters, HDU Planner profile and MDU launcher by SHA-256. Install the matched set using the [field checklist](../../../docs/operations/field_setup_checklist.md). Additional model names in the Console describe supported installations. The files distributed here are listed below.

| Model and manifest | Policy directory under `foxglove_policies/` | Planner hit scale at first use | Body tilt selector |
| --- | --- | ---: | --- |
| [FT48 137000](foxglove_policies/model137000/manifest.json) | [model137000/ft48_137000](foxglove_policies/model137000/ft48_137000/) | 1.00 | Hidden |
| [FT89 159000](foxglove_policies/model159000/manifest.json) | [model159000/ft89_159000](foxglove_policies/model159000/ft89_159000/) | 0.85 | Hidden |
| [FT128 163000](foxglove_policies/model163000/manifest.json) | [model163000/ft128_163000](foxglove_policies/model163000/ft128_163000/) | 1.00 | Hidden |
| [FT166 196000](foxglove_policies/model196000/manifest.json) | [model196000/ft166_196000](foxglove_policies/model196000/ft166_196000/) | 0.80 | Mocap by default, Pelvis IMU optional |

The scale column comes from the bundled Planner JSON. Check saved settings on the target robot. Each profile uses schema 4, shared session HOME, a fixed hit plane at x = 0 and a forehand/backhand split at y = −0.34 m relative to HOME. All four deployment ONNX files are in regular Git. [Training checkpoints](../../../hope_training/supermimic_hope/README.md) use Git LFS.

FT48-137000 is the SuperMimic 1.0 release (author: dongc1). To use, train and test it, see the
[English guide](../../../hope_training/supermimic_hope/docs/SUPERMIMIC_V1.0_EN.md) or the
[中文指南](../../../hope_training/supermimic_hope/docs/SUPERMIMIC_V1.0_ZH.md).

FT166-196000 was fine-tuned from FT48 in 12 steps. Its ONNX graph clamps target Z relative to the pelvis to [−0.19, 0.53] m and limits target velocity by axis. These bounds are distinct from the Planner's hit scale. For deployment, training and fine-tuning order see the
[English guide](../../../hope_training/supermimic_hope/docs/FT166_196000_EN.md) and the
[中文指南](../../../hope_training/supermimic_hope/docs/FT166_196000_ZH.md).

## Packaging and body tilt

The [native packager](../scripts/build_a3_deploy_pkg.sh) and [Python reference configuration](../config/hope_pingpong_runtime.yaml) default to FT48. For another actor, pass the absolute path to its `policy/` subdirectory as `--policy-dir` to the packager. The packager generates a generic launcher. To use the Console switch, stage the complete FT166 directory with the [FT166 field launcher](foxglove_policies/model196000/ft166_196000/run_a3_pingpong.sh) and a compatible native Runner. Follow the [FT166 catalog instructions](../../../hope_training/supermimic_hope/docs/FT166_196000_EN.md#2-deployment) on both boards.

The [Console procedure](../../../foxglove/extensions/hope-a3-console/README.md#body-tilt) saves the selection beside the installed MDU launcher. Only FT166's bundled launcher reads `base_tilt_from_imu`. The [Runner](../README.md#pelvis-imu-tilt) takes roll and pitch from the pelvis IMU when enabled. It still needs optical heading and position. The FT48, FT89 and FT128 field launchers have no per-model tilt control.

For reproducing experiments with retired actors, use the repository tree at
`27dedcd580f0b84043b8d617949e5be5424018f6`. This revision also contains the
21800 Gate3 bundle and the 14600 training baseline.
