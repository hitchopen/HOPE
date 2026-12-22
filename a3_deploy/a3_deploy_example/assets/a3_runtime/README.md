# Public A3 runtime assets

The public package builder defaults to FT48 137000. See the [model catalog](../../models/README.md) for all four receive-only bundles. Use the FT166 field launcher to expose its optional pelvis IMU setting.

The shared Runner also supports separate motion and locomotion workflows.

- [Serve motions](serve/motions/) contains eight SDK-order CSVs. The [builder](../../scripts/build_a3_deploy_pkg.sh) stages the v23 model14600 timeline, v22 and v23-12600 with their recipes. The selected model determines whether a serve is available.
- `teleop_humanlike/`: `humanlike.yaml`, actor and velocity encoder used by the
  native Xbox locomotion adapter; use the example builder’s `--teleop-policy-dir` to stage these assets.
- `motions/pp_serve_v1_fixed.csv` and its manifest: retained public legacy clip.

Build with `scripts/build_a3_deploy_pkg.sh` from `a3_deploy_example/`. It selects
the public ping-pong YAML and FT48-137000 by default. `--without-teleop` explicitly
omits the HumanLike assets. The older generic A3 configs refer to additional
vendor models/RKNN/reference datasets; those are not dependencies of this public
ping-pong package and are not the default public workflow.

## Serving references

- [Smooth centre v14](serve/motions/a3p_op3_serve025_smooth_center_v14.csv) is an earlier Kernel-mode serve. Its 468 frames play before the return to Stand. v12 remains a historical reference. v13 was rejected after hardware jitter feedback.
- [0807 robot model with OP3 gripper](robots/A3PingPong-with-gripper/README.md)
  and its relative mesh files.
- Timing and validation limits are in
  [Runner and serving](../../../../docs/operations/runtime_xbox.md).

See [Runtime operation](../../../../docs/operations/runtime_xbox.md) for installation
and package build instructions.
