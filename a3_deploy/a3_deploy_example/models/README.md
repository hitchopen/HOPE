# Receive policies

The field catalog contains FT48-137000, FT89-159000, FT128-163000 and FT224-209000. Each bundle under
`foxglove_policies/` includes the ONNX actor, deploy and Planner parameters,
a receive-only marker and its launcher. All of them use PPQ004 and normal mocap play. Follow the [field setup checklist](../../../docs/operations/field_setup_checklist.md) for NatNet or VRPN acquisition and acceptance.
Each model's `manifest.json` gives its asset paths and SHA-256 digests.

FT48-137000 is the SuperMimic 1.0 release (author: dongc1). To use, train and test it, see the
[English guide](../../../hope_training/supermimic_hope/docs/SUPERMIMIC_V1.0_EN.md) or the
[中文指南](../../../hope_training/supermimic_hope/docs/SUPERMIMIC_V1.0_ZH.md).

FT224-209000 was fine-tuned from FT48 in 16 steps and **must run with the body tilt from the pelvis IMU**. Its files, deployment, training
and fine-tuning order are described in the [English guide](../../../hope_training/supermimic_hope/docs/FT224_209000_EN.md) and the
[中文指南](../../../hope_training/supermimic_hope/docs/FT224_209000_ZH.md).

The native package and the reference simulator default to FT48-137000.
For native packaging of FT89, pass
`--policy-dir a3_deploy/a3_deploy_example/models/foxglove_policies/model159000/ft89_159000/policy`
as an absolute path when invoking the example packager.

The Console's "Body tilt" row (policy roll / pitch from the pelvis IMU instead of the mocap) appears only for a
model whose installed launcher supports it: `run_a3_pingpong.sh` exports `HOPE_BASE_TILT_FROM_IMU=1` when the file
`base_tilt_from_imu` next to it contains `1`, and the Runner then takes roll and pitch from the IMU and heading and
position from the mocap. The FT224 209000 launcher supports this, and its bundle contains the file set to `1`. A launcher that does not read that file always uses the mocap and the row stays hidden; the
FT48 137000, FT89 159000 and FT128 163000 launchers are of this kind.

For reproducing experiments with retired actors, use the repository tree at
`27dedcd580f0b84043b8d617949e5be5424018f6`. This revision also contains the
21800 Gate3 bundle and the 14600 training baseline.
