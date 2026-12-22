# Video-to-robot retargeting: setup, workflow, and validation

Use this guide to turn a monocular video into a robot motion reference and inspect the
result before training. The worked commands target HOPE's Agibot A3, but the video,
workspace, action intervals, body shape, and reference poses are supplied by the reader.
No particular recording, username, workstation, or previous motion collection is required.

The workflow is:

```text
video → upright, fixed-rate clip → GVHMR human estimate → SMPL-X joints
      → GMR robot IK → resampling + robot FK → baseline NPZ
      → optional task corrections → final NPZ + human/robot comparison videos
```

The examples in [examples/retargeting](examples/retargeting/) provide an executable
**baseline**, including NPZ export and playback. Contact correction, racket orientation,
and a common HOLD are task-dependent refinements described below; the baseline does
not silently apply them or certify a motion as ready for training.

## 1. Inputs and scope

Prepare the following before running the pipeline:

| Input | What to supply |
| --- | --- |
| Video | A full-body recording with visible feet and working arm; preserve the original file |
| Selection | A context interval, then the action interval within that context |
| Robot model | An MJCF with its mesh assets, consistent with the target training robot |
| IK mapping | Human joint → robot body mappings, scale factors, orientation offsets, and weights |
| Export contract | Explicit ordered joint and body names expected by the motion consumer |
| Human model | Licensed SMPL-X model files and the GVHMR inference checkpoints |
| Optional references | A shared ready/HOLD pose and a validated tool orientation for the intended task |

Record one visible person at a time when possible. Keep the feet and racket hand in
frame, reduce occlusion and motion blur, and include preparation and recovery around
the action. Keep mirrored recordings distinguishable from ordinary footage: screen-left
is not necessarily the person's anatomical left. Confirm the working hand and stepping
foot from the video before applying constraints.

An existing motion bank is optional. For a new collection, define and validate its
common HOLD once. Reuse human shape parameters only across clips of the **same person**.
Do not import another person's betas, another robot's stance width, or another action's
strike frame as universal defaults.

## 2. Create a workspace on your machine

Run from your Hope_v11 checkout. Replace the video path and example timing values.
Use a new action/version directory for each attempt; the export and playback examples
refuse to overwrite existing outputs.

```bash
export HOPE_REPO="$(git rev-parse --show-toplevel)"
export EXAMPLES="$HOPE_REPO/docs/examples/retargeting"
export WORK="$HOME/retarget-work"
export ACTION_ID=action_001
export RUN="$WORK/activation/$ACTION_ID"
export INPUT_VIDEO=/absolute/path/to/your_video.mov

# Example values only: choose these by reviewing your recording.
export CONTEXT_START=0.0
export CONTEXT_DURATION=3.0
export ACTION_START=0.5   # Relative to the beginning of the context clip
export ACTION_END=2.4     # Relative to the beginning of the context clip

mkdir -p "$WORK/vendor" "$WORK/models" "$RUN/processing" "$RUN/videos"
```

Suggested layout:

```text
retarget-work/
├── vendor/GVHMR/                  # Pinned source and its inference checkpoints
├── vendor/GMR/                    # Pinned retargeting source
├── models/smplx/SMPLX_NEUTRAL.npz
├── references/                    # Optional shared HOLD and tool references
└── activation/
    ├── action_001/
    │   ├── processing/            # Context video, human estimate, raw NPZ, logs
    │   ├── videos/                # Human footage and NPZ playback
    │   ├── motion.npz             # Reviewed final motion, after any corrections
    │   ├── motion.yaml            # Training sidecar, when required
    │   └── metadata.json          # Input identity, parameters, versions, checks
    └── action_002/
```

`activation` is an organizational convention, not a required hardcoded path in the
examples. Each action should have its own NPZ and corresponding review video.

## 3. Environment and source installation

### 3.1 Supported workflow and version selection

The documented inference route uses Linux with an NVIDIA GPU and CUDA-enabled PyTorch.
GMR IK and NPZ export run on CPU; MuJoCo playback uses an available OpenGL/EGL backend.
Isaac Sim and ROS are not required for these offline stages. This is not a claim that
the same installation commands work unchanged on macOS, Windows, or every GPU.

Choose a mutually compatible **Python + PyTorch + torchvision + CUDA + PyTorch3D** set.
The table gives a previously exercised profile, not minimum hardware requirements or
a requirement to reproduce one operating-system image.

| Component | Reference version | Role |
| --- | --- | --- |
| Python | 3.10 | Common environment for inference and export |
| PyTorch / torchvision | 2.7.0+cu128 / 0.22.0+cu128 | Neural inference; CUDA runtime 12.8 |
| PyTorch3D | 0.7.9+pt2.7.0cu128 in the recorded environment | Rotation and geometry operations; native ABI must match PyTorch |
| SMPL-X | 0.1.28 | Human shape and pose model |
| MuJoCo / Mink | 3.9.0 / 1.2.0 | Robot FK, rendering, and IK tasks |
| qpsolvers / daqp | 4.12.0 / 0.8.7 | QP interface and selected GMR solver |
| NumPy / SciPy | 1.23.5 / 1.15.3 | Arrays, filtering, interpolation, and numerical optimization |
| OpenCV / Pillow | 4.11.0.86 / 12.2.0 | Video and image utilities |
| Ultralytics / pycolmap | 8.2.42 / 4.0.4 | Person tracking and camera-motion estimation |
| Lightning / Hydra | 2.6.5 / hydra-core 1.3.0 | GVHMR execution and configuration |
| FFmpeg | 8.0.1 was exercised | Video preparation and encoding, including libx264 |

[requirements-reference.txt](examples/retargeting/requirements-reference.txt) contains the
recorded pip package pins, excluding PyTorch, torchvision, PyTorch3D, and editable GMR/GVHMR.
It is a reference environment inventory, including optional packages, rather than a
minimal dependency list. A fresh installation using it has not been validated on every
machine. If your GPU requires a different PyTorch/CUDA profile, update the compatible
set together, test it, and retain your own lock files.

### 3.2 Install source at explicit revisions

The commands below use the source revisions inspected for the documented interfaces.
Keep local changes with the revision record. The included GVHMR patch adds
`--skip_render` and delays imports of rendering/KNN code until needed.

```bash
git clone https://github.com/zju3dv/GVHMR.git "$WORK/vendor/GVHMR"
git -C "$WORK/vendor/GVHMR" checkout 6ec3ca39336c50492c0fae65fba2fb831fc7d866
git -C "$WORK/vendor/GVHMR" apply --check "$EXAMPLES/gvhmr-compat.patch"
git -C "$WORK/vendor/GVHMR" apply "$EXAMPLES/gvhmr-compat.patch"

git clone https://github.com/YanjieZe/GMR.git "$WORK/vendor/GMR"
git -C "$WORK/vendor/GMR" checkout bb1bbe40774794fceb2a7c579a3464a28e68c844

export GVHMR_DIR="$WORK/vendor/GVHMR"
export GMR_DIR="$WORK/vendor/GMR"
```

The A3 example supplies its own IK mapping and registers the supplied MJCF with GMR.
It does not depend on an upstream `--robot agibot_a3` option or a private robot asset path.
The source projects are [GVHMR](https://github.com/zju3dv/GVHMR) and
[GMR](https://github.com/YanjieZe/GMR).

### 3.3 Install dependencies

Install Conda or Miniforge and an NVIDIA driver compatible with your selected CUDA
runtime. The following commands illustrate the reference profile:

```bash
conda create -y -n robot-retarget -c conda-forge python=3.10 pip ffmpeg libstdcxx-ng
conda activate robot-retarget

python -m pip install --no-deps torch==2.7.0+cu128 torchvision==0.22.0+cu128 \
  --index-url https://download.pytorch.org/whl/cu128
python -m pip install --no-deps -r "$EXAMPLES/requirements-reference.txt"

# Supply a wheel matching this Python, PyTorch, CUDA, and platform combination.
export PYTORCH3D_WHEEL=/absolute/path/to/a/compatible/pytorch3d.whl
python -m pip install --no-deps "$PYTORCH3D_WHEEL"
python -m pip install --no-deps --no-build-isolation -e "$GVHMR_DIR" -e "$GMR_DIR"

export PYTHONPATH="$GMR_DIR:$GVHMR_DIR${PYTHONPATH:+:$PYTHONPATH}"
export OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=4 MKL_NUM_THREADS=4
export MUJOCO_GL=egl
```

The wheel path above is a required user input, not a file shipped with this repository.
Obtain a compatible wheel or build PyTorch3D from a recorded source revision using the
[official installation instructions](https://github.com/facebookresearch/pytorch3d/blob/main/INSTALL.md).
A source build also requires the matching CUDA development toolkit and compiler setup;
a prebuilt wheel does not require compiling this extension locally. Do not mix a cu121
PyTorch3D wheel with a cu128 PyTorch installation.

The pinned GVHMR checkout has an older torch 2.3/cu121 requirements file. Do not install
it over the reference profile above. Its [installation guide](https://github.com/zju3dv/GVHMR/blob/main/docs/INSTALL.md)
also describes checkpoints and the optional DPVO route. The baseline here uses SimpleVO,
so DPVO installation is unnecessary.

Check the actual installation before processing a video:

```bash
python - <<'PY'
import importlib.metadata as md
import torch, mujoco, smplx, pytorch3d._C
from pytorch3d.ops import knn_points
from qpsolvers import available_solvers
assert torch.cuda.is_available(), "GVHMR inference requires CUDA in this workflow"
assert 'daqp' in available_solvers
x = torch.zeros((1, 2, 3), device='cuda')
knn_points(x, x, K=1)
for name in ['torch', 'torchvision', 'pytorch3d', 'smplx', 'mujoco', 'mink', 'daqp']:
    print(name, md.version(name))
print('GPU:', torch.cuda.get_device_name())
PY
ffmpeg -version
```

## 4. Obtain human models and select robot assets

### 4.1 Human models and checkpoints

Obtain SMPL-X under its license from the [SMPL-X project](https://smpl-x.is.tue.mpg.de/).
Follow the pinned GVHMR `docs/INSTALL.md` to obtain its inference checkpoints. The expected
layout for this inference profile is:

```text
$WORK/models/smplx/SMPLX_NEUTRAL.npz
$GVHMR_DIR/inputs/checkpoints/
├── body_models/smplx/SMPLX_NEUTRAL.npz
├── gvhmr/gvhmr_siga24_release.ckpt
├── hmr2/epoch=10-step=25000.ckpt
├── vitpose/vitpose-h-multi-coco.pth
└── yolo/yolov8x.pt
```

Use the same SMPL-X model for inference and retargeting. Either copy it to both locations
or use a valid symlink on the receiving machine. Model weights and licensed body models
are not included in this repository. Record their checksums in your run metadata.

The supplied `run_gvhmr.py` sets `torch.load(..., weights_only=False)` for compatibility
with these older checkpoints. Load only files from a trusted source. `--skip_render`
avoids the separate human-mesh rendering stage and its additional SMPL rendering assets.

### 4.2 A3 model and array ordering

For an initial A3 export, the repository provides a model at:

```bash
export ROBOT_MJCF="$HOPE_REPO/a3_deploy/A3_MuJoCo_Sim/aimrt_mujoco_sim/src/models/bin/cfg/model/a3_pingpong/a3_pingpong.xml"
export IK_CONFIG="$EXAMPLES/smplx_to_a3.json"
export MOTION_CONTRACT="$EXAMPLES/a3_motion_contract.json"
```

The scene includes robot and auxiliary bodies. The exporter selects the robot's root,
joints, and bodies by name and exports only the configured contract. Mesh paths are
relative to the model; preserve the complete asset directory when copying it.

Before using the result for training, verify that joint origins, axes, limits, body
names, and tool mount agree with the **actual training asset**. A deployment scene and
a training URDF can differ even when both are named A3. Supply the matching MJCF through
`--mjcf`; do not fix a geometry mismatch by changing exported body coordinates alone.

The example contract contains A3's 31 joint names and 32 body names in the required
order. It is independent of any recorded motion. Another robot or articulation schema
needs its own contract and IK mapping. Do not infer export order from MuJoCo IDs or
alphabetical sorting. See [REPLACE_MOTIONS.md](REPLACE_MOTIONS.md) for the consumer schema.

## 5. Prepare and inspect an arbitrary video

Inspect frame rate, dimensions, duration, and orientation metadata:

```bash
ffprobe -v error -show_streams -show_format -of json "$INPUT_VIDEO" \
  > "$RUN/processing/source_probe.json"

# FFmpeg applies rotation metadata by default. Keep aspect ratio and an even height.
ffmpeg -v error -n -ss "$CONTEXT_START" -i "$INPUT_VIDEO" -t "$CONTEXT_DURATION" \
  -vf 'scale=720:-2,fps=30' -an -c:v libx264 -crf 18 -pix_fmt yuv420p \
  -metadata:s:v:0 rotate=0 "$RUN/processing/context.mp4"

ffmpeg -v error -n -i "$RUN/processing/context.mp4" -frames:v 1 \
  "$RUN/processing/orientation_check.png"
sha256sum "$INPUT_VIDEO" "$RUN/processing/context.mp4" > "$RUN/processing/input_sha256.txt"
```

Open the preview and confirm that the person is upright, fully visible, and not mirrored
unexpectedly. Do not apply a hardcoded `transpose=clock` to every input. If metadata is
absent or wrong, explicitly choose the required rotation, disable automatic rotation,
and record that choice. Normalize variable-frame-rate input to the inference rate.

Keep some context before and after the selected action. All `--start`/`--end` values
used by the exporter below are **relative to the normalized context clip**, not the
original recording. For a context with N frames at 30 Hz, the last available sample is
`(N-1)/30` seconds, not `N/30`.

## 6. Estimate human motion

Run from the GVHMR checkout because its checkpoint paths are relative to that directory:

```bash
(
  cd "$GVHMR_DIR"
  python "$EXAMPLES/run_gvhmr.py" \
    --video "$RUN/processing/context.mp4" \
    --output_root "$RUN/processing/gvhmr" --skip_render --verbose
) > "$RUN/processing/gvhmr.log" 2>&1

export HUMAN_PREDICTION="$RUN/processing/gvhmr/context/hmr4d_results.pt"
test -s "$HUMAN_PREDICTION"
```

The pinned demo uses YOLO person tracking, ViTPose keypoints, HMR2 features, SimpleVO
camera rotation estimation, and GVHMR prediction. It writes preprocessing caches and
`smpl_params_global` in `hmr4d_results.pt`.

For a genuinely fixed camera, add `--static_cam`. For a moving camera, retain camera
motion estimation. This choice depends on capture conditions. The standard SimpleVO
path uses SIFT with scale 0.5 and step 8 in the pinned implementation.

Inspect the tracking/keypoint overlays before continuing. Wrong-person tracking,
severe occlusion, or swapped left/right estimates should be corrected at this stage.
Changing a file's contents while reusing its output directory can reuse stale caches.
Use a new action/version directory whenever the source, interval, rotation, or camera
mode changes; preserve the old cache with its input hashes.

## 7. Retarget and export a baseline NPZ

The supplied [gvhmr_to_npz.py](examples/retargeting/gvhmr_to_npz.py) accepts explicit
inputs and does not read any prior motion bank:

```bash
python "$EXAMPLES/gvhmr_to_npz.py" \
  --prediction "$HUMAN_PREDICTION" \
  --body-models "$WORK/models" \
  --mjcf "$ROBOT_MJCF" --ik-config "$IK_CONFIG" --contract "$MOTION_CONTRACT" \
  --start "$ACTION_START" --end "$ACTION_END" \
  --input-fps 30 --output-fps 50 \
  --output "$RUN/processing/raw_motion.npz" \
  > "$RUN/processing/retarget.log" 2>&1
```

The example:

1. Uses the median estimated body shape from the supplied clip, or an explicit `.npy`
   shape vector supplied with `--betas`. SMPL-X tensors are expanded to the full frame
   batch, including expression, hands, and face, to avoid broadcast mismatches.
2. Converts SMPL-X output into GMR's human joint frames and registers the supplied robot
   model and IK mapping. It warms up IK on the first context frame, then processes all
   frames sequentially with `solver='daqp'` and `use_velocity_limit=False`.
3. Applies an optional five-frame quadratic Savitzky–Golay filter to translation and
   hinge joints. `--smooth-window 0` disables it. PCHIP resamples those channels, and
   SLERP resamples root orientation.
4. Selects the requested action interval, applies an optional world-Z rotation with
   `--heading-deg`, and recenters initial root X/Y. `--ground-offset` applies only a
   constant root-Z shift; it does not pin support feet or estimate contacts.
5. Clips limited hinge joints to model bounds and reports the maximum clipping amount.
   It recomputes all body arrays by FK and velocities from the final sampled poses.

Outputs are `raw_motion.npz`, `raw_motion.qpos.npy`, and `raw_motion.json`. The JSON
records the arguments, input hashes, body shape, array order, versions, and diagnostic
values. Its status is `RAW_REQUIRES_REVIEW`: speed limits, contacts, tool orientation,
and dynamic tracking have not been validated by this baseline exporter.

With output rate f and requested duration d, the baseline produces `floor(d*f)+1`
samples and records the actual last sample time. Do not stretch time silently to force
a particular frame count.

For another person, use their measured height via `--human-height`, or review the
fallback GMR beta-based height proxy. If lower-body geometry produces an artificial
squat, calibrate a scale from neutral robot/human pelvis-to-foot lengths, then supply
`--lower-body-scale`. Keep that calibration tied to the model and person; do not copy
a numerical scale from an unrelated clip. Set `--heading-deg` after inspecting the
world frame, rather than assuming every camera records the person facing +X.

## 8. Task-specific refinement

These are adaptation procedures, not extra flags implemented by the baseline exporter.
Use a versioned postprocessor for the chosen task, preserve the raw result, and record
all parameters. A visual comparison is required after each material change.

### 8.1 Shared ready/HOLD pose and stance

Choose a validated training rest pose or author a feasible pose for the target robot.
Store root pose, ordered joints, foot positions/orientations, and model identity as a
shared reference. Measure stance width using a stated convention, such as the lateral
distance between ankle centers. Express lengths in meters.

To narrow stance, move foot targets around the selected support center and solve leg
IK with joint bounds. Update the root as needed for reachability. Recompute whole-body
FK afterward. Multiplying foot position arrays without changing joints creates an
inconsistent NPZ. Apply the same canonical HOLD to every motion in a collection and
verify initial/final poses and trailing zero-velocity frames consistently.

### 8.2 Contacts and stepping

| Action | Contact plan to establish from footage |
| --- | --- |
| Standing forehand or backhand | Both feet planted during the selected standing phase |
| Stepping forehand or backhand | Identify the actual swing foot; keep the other foot planted |
| Multiple steps or turns | Define contact intervals separately for each foot and phase |

Forehand/backhand labels do not determine which leg steps. Parameterize support side,
swing side, contact intervals, foot yaw, step vector, clearance, and recovery timing.
During a planted interval, constrain the full support-foot pose, using foot geometry to
measure sole height. An ankle origin is above the sole and is not a ground-contact point.
A small explicit numerical clearance can be used; distinguish it from unintended lift.

For a single step, estimate movement relative to the support foot to reduce common
camera drift. If a reduced step is desired, scale the displacement vector from the
initial foot position, not the absolute world coordinates. Interpolate horizontal
motion smoothly and add a bounded swing-height curve. One possible profile is:

```text
s(u) = 10*u^3 - 15*u^4 + 6*u^5,  0 <= u <= 1
p_xy(u) = p_start_xy + s(u) * (p_end_xy - p_start_xy)
z_lift(u) = clearance * 64*u^3*(1-u)^3
```

Solve leg IK at every frame with position/orientation targets, joint bounds, and a
previous-frame initial guess. Keep root motion compatible with both legs. Check residuals,
foot sliding, sole penetration, and speed after solving; flat, parallel feet are a
configurable constraint for suitable motions, not a rule for every gait or toe-off.

### 8.3 Wrist and racket orientation

Human pose estimation does not independently establish a racket's face orientation.
Identify the tool mount transform and intended striking face in the target robot model.
Use a reviewed reference for the same action class, explicit tool tracking, or manually
specified orientation keyframes. Do not borrow a backhand grip for a forehand solely
because its wrist position looks plausible.

Fit arm position and orientation jointly, using a bounded least-squares residual such as:

```text
[position_weight * wrist_position_error,
 orientation_weight * rotation_vector(target_R.T @ actual_R),
 continuity_weight * (q - previous_q),
 source_weight * (q - original_q)]
```

Use continuous rotation interpolation, consistent quaternion signs, and temporal
regularization to prevent adjacent frames from selecting different IK branches.
A short fixed-grip interval around impact can suppress wrist twitching when appropriate;
choose its timing from the new action. Verify that it preserves the intended swing.

Compute tool center and normal from the mount transform. If the model uses a wrist-local
center offset r and normal n, then `p_tool = p_wrist + R_wrist*r` and
`n_world = R_wrist*n`. Include any additional mount rotation in n. Check the normal
against the desired contact direction and tool velocity. The threshold, face sign,
mount offset, and strike frame are task parameters, not universal constants.

A peak in wrist forward velocity can suggest a strike phase but is not proof of physical
ball contact. Confirm the phase in the footage; use ball/tool observations when available.

### 8.4 Clean recovery

Retain the desired follow-through, then return directly to the canonical HOLD. A quintic
bridge can match entry position, velocity, and acceleration and reach the endpoint with
zero velocity and acceleration. Specify durations in seconds and derive frame indices
from the chosen output rate. Reapply contact IK during recovery and recheck continuity.

Avoid an intermediate low pose followed by a second departure toward HOLD unless that
sequence is intentional. Store a quiet HOLD tail, then recompute FK and all velocities
from the final trajectory. Inspect derivatives at transitions, including the start of
the static tail, rather than merely zeroing velocity arrays over moving poses.

## 9. Export contract and review videos

For the A3 full-body contract, use the following arrays. F is the frame count; it is not
fixed to one example recording.

| Field | dtype / shape | Convention |
| --- | --- | --- |
| fps | int64, (1,) | Output sampling rate |
| joint_pos / joint_vel | float32, (F, 31) | Ordered hinge angles in rad and velocities in rad/s |
| body_pos_w / body_lin_vel_w | float32, (F, 32, 3) | World position in m and velocity in m/s |
| body_quat_w | float32, (F, 32, 4) | Unit quaternions, wxyz |
| body_ang_vel_w | float32, (F, 32, 3) | World angular velocity in rad/s |

Align the intended training frame to +X forward, +Y left, and +Z up. Keep the contract
beside the output. For this A3 contract, body 31 is the right wrist, not an independently
tracked racket center. Compute angular velocity on SO(3), not by differentiating four
quaternion components. Sample duration is `(F-1)/fps`; video playback duration is `F/fps`.

Render from the NPZ that will actually be reviewed or consumed. Start with the baseline:

```bash
python "$EXAMPLES/render_npz.py" \
  --npz "$RUN/processing/raw_motion.npz" --mjcf "$ROBOT_MJCF" \
  --contract "$MOTION_CONTRACT" --azimuth -145 \
  --output "$RUN/videos/robot_front.mp4"
python "$EXAMPLES/render_npz.py" \
  --npz "$RUN/processing/raw_motion.npz" --mjcf "$ROBOT_MJCF" \
  --contract "$MOTION_CONTRACT" --azimuth -90 \
  --output "$RUN/videos/robot_side.mp4"

# Read the exported sample count and rate instead of assuming a clip length.
export MOTION_NPZ="$RUN/processing/raw_motion.npz"
read -r FRAME_COUNT OUTPUT_FPS < <(python - <<'PY'
import os, numpy as np
with np.load(os.environ['MOTION_NPZ'], allow_pickle=False) as a:
    print(len(a['joint_pos']), int(a['fps'][0]))
PY
)
ffmpeg -v error -n -ss "$ACTION_START" -i "$RUN/processing/context.mp4" \
  -vf "scale=-2:480,fps=$OUTPUT_FPS" -frames:v "$FRAME_COUNT" -an \
  -c:v libx264 -pix_fmt yuv420p "$RUN/videos/human.mp4"
ffmpeg -v error -n -i "$RUN/videos/human.mp4" \
  -i "$RUN/videos/robot_front.mp4" -i "$RUN/videos/robot_side.mp4" \
  -filter_complex '[0:v][1:v][2:v]hstack=inputs=3:shortest=1[v]' \
  -map '[v]' -an -c:v libx264 -pix_fmt yuv420p "$RUN/videos/comparison.mp4"
ffmpeg -v error -n -i "$RUN/videos/comparison.mp4" \
  -vf 'setpts=2*PTS' -an -c:v libx264 "$RUN/videos/comparison_slow.mp4"
```

The comparison commands above assume the baseline's direct source-time correspondence.
If a refiner inserts preparation, recovery, or HOLD frames, maintain an explicit mapping
from each output frame to a source timestamp or a generated phase. Pad/hold source frames
where needed and label generated motion. Do not present an invented recovery as something
the person performed. Regenerate the videos from the final NPZ after corrections.

## 10. Validation and handoff

Validate in layers and keep the measurements in a per-action report:

1. **Data:** required fields, names/order, frame counts, finite values, dtype, quaternion
   norms, frame convention, and source/output timing.
2. **Kinematics:** joint limits, actual URDF velocity limits, FK agreement with exported
   body arrays, and velocity agreement with derivatives of exported poses.
3. **Contacts:** sole heights and penetration, stationary support during contact intervals,
   planned step distance, foot yaw/tilt, and reachable IK residuals.
4. **Task:** action identity, correct working hand and step side, tool-face orientation,
   strike timing, wrist continuity, follow-through, and one clean recovery.
5. **Collection:** one canonical HOLD where required, matching model/schema, and consistent
   units and rate. Compare pose arrays and trailing velocities across all clips.
6. **Videos:** complete decoding, expected frame counts/rates, correct source alignment,
   and direct playback of the delivered NPZ.

The example renderer checks position FK agreement while replaying. It does not replace
all the validation layers above. Position clipping and a successful render alone do not
establish dynamic trackability, collision clearance, or hardware stability. Evaluate
closed-loop tracking separately when the project reaches that stage.

Retain the original video identity, context selection, preprocessing transform, camera
mode, checkpoint hashes, source revisions and patches, robot assets, contract, raw human
estimate, raw retarget, refinement code/parameters, final NPZ, review videos, and reports.
Save environment records on the machine that performed the run:

```bash
python -m pip freeze > "$RUN/processing/pip-freeze.txt"
conda list --explicit > "$RUN/processing/conda-explicit.txt"
git -C "$GVHMR_DIR" rev-parse HEAD > "$RUN/processing/gvhmr-revision.txt"
git -C "$GVHMR_DIR" diff > "$RUN/processing/gvhmr-local.patch"
git -C "$GMR_DIR" rev-parse HEAD > "$RUN/processing/gmr-revision.txt"
sha256sum "$ROBOT_MJCF" "$IK_CONFIG" "$MOTION_CONTRACT" \
  > "$RUN/processing/robot-inputs.sha256"
ffmpeg -v error -xerror -i "$RUN/videos/comparison.mp4" -f null -
```

A handoff must include required custom source files and robot meshes as well as commit
IDs; a patch alone can omit untracked files. Document where licensed model files come
from. For training, author the motion sidecar with the final frame count, strike and
recovery phases, joint order, and tool convention; see [REPLACE_MOTIONS.md](REPLACE_MOTIONS.md).
Selecting or replacing training references remains a separate operation.

## 11. Troubleshooting and validation scope

| Symptom | Inspect or change |
| --- | --- |
| Rotated, cropped, or mirrored person | Check the first preprocessed frame, video metadata, transform, and anatomical left/right |
| Motion does not change after changing input | Use a new output directory; check all GVHMR caches and their input identity |
| torch.load weights_only error | Use the supplied compatibility launcher with trusted checkpoint files |
| PyTorch3D undefined symbol / CUDA error | Match Python, PyTorch, torchvision, CUDA runtime, and wheel ABI; rebuild if necessary |
| `--skip_render` is unknown | Check the pinned GVHMR revision and apply the included compatibility patch |
| SMPL-X batch/expression error | Use explicit per-frame tensors, consistent beta dimensions, and the intended body model |
| A3 mapping is missing from upstream GMR | Use the example's explicit MJCF/IK mapping registration |
| Unnatural squat or extreme joint clipping | Check human scale, neutral leg lengths, mapping offsets, and target model geometry |
| Support foot lifts or slides | Add contact constraints in refinement; a constant root-height shift is insufficient |
| Wrist flips or the wrong racket face leads | Check mount frames, action-specific orientation targets, IK continuity, and impact interval |
| Extra movement before HOLD | Use one recovery destination and check entry/exit derivatives and foot contacts |
| EGL fails | Check the host's driver/EGL setup and MUJOCO_GL; choose another supported rendering backend if needed |
| FK mismatch during replay | Use the same model and contract for export and rendering; check root and quaternion conventions |

The portable baseline examples were exercised on two different cached human motions,
with different sampling/heading settings, using the repository A3 model and separate
output directories. NPZ playback and the GVHMR patch against its pinned source were
also checked. These tests used an existing compatible environment. A clean installation
on a second machine, automatic task refinement for arbitrary recordings, and closed-loop
robot performance have not been established by this documentation change.
