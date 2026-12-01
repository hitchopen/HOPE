# Receive policies

The field catalog contains FT48-137000 and FT89-159000. Each bundle under
`foxglove_policies/` includes the ONNX actor, deploy and Planner parameters,
a receive-only marker and its launcher. Both policies use PPQ004 and normal mocap play. Follow the [field setup checklist](../../../docs/operations/field_setup_checklist.md) for NatNet or VRPN acquisition and acceptance.
Each model's `manifest.json` gives its asset paths and SHA-256 digests.

FT48-137000 is the SuperMimic 1.0 release (author: dongc1). To use, train and test it, see the
[English guide](../../../hope_training/supermimic_hope/docs/SUPERMIMIC_V1.0_EN.md) or the
[中文指南](../../../hope_training/supermimic_hope/docs/SUPERMIMIC_V1.0_ZH.md).

The native package and the reference simulator default to FT48-137000.
For native packaging of FT89, pass
`--policy-dir a3_deploy/a3_deploy_example/models/foxglove_policies/model159000/ft89_159000/policy`
as an absolute path when invoking the example packager.

For reproducing experiments with retired actors, use the repository tree at
`27dedcd580f0b84043b8d617949e5be5424018f6`. This revision also contains the
21800 Gate3 bundle and the 14600 training baseline.
