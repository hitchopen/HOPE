# SuperMimic 1.0: user, training and test guide

**Version 1.0 · Policy ft48_137000 · Author: dongc1** · [中文版](SUPERMIMIC_V1.0_ZH.md)

SuperMimic trains the four-stroke table-tennis policy of the A3 robot (stand and step, forehand and backhand). It fits
a differentiable model of the robot on simulated data and improves the policy by backpropagating through that model.
Training runs on MuJoCo-Warp and PyTorch only; Isaac is not needed.

> **The results in this guide were measured in simulation. On the real robot, you need to tune the Planner**
> ([section 2.1](#21-tune-the-planner-on-the-real-robot)).

Run every command from the repository root unless a block starts with `cd`.

## 1. What the release contains

| What | Where |
| --- | --- |
| **Deployment bundle** (ONNX, `deploy.yaml`, Planner parameters, launcher) | `a3_deploy/a3_deploy_example/models/foxglove_policies/model137000/ft48_137000/` |
| The same policy files (ONNX and `deploy.yaml` only) | `hope_training/supermimic_hope/models/ft48_137000/policy/` |
| Training checkpoint `model_137000.pt` (188 MB, Git LFS) | `hope_training/supermimic_hope/models/ft48_137000/` |
| Training recipe | `hope_training/supermimic_hope/train_ft48.sh` |
| All settings of the released run | `hope_training/supermimic_hope/configs/ft48_137000.json` |
| Trainer | `hope_training/supermimic_hope/supermimic_hope/core/` |
| Planner question bank (short-notice strokes) | `hope_training/supermimic_hope/assets/general_questions_v1_g1234_urdf2_home058_split034.npz` |
| Motion clips, arm adapter, clip question bank (Git LFS) | `hope_training/whole_body_tracking/assets/wide_stroke_v26_urdf2_plane058_20261110/` |
| Bundle builder (checkpoint to deployable files) | `hope_training/supermimic_hope/tools/build_bundle.py` |
| Gate3 scenes and analysis | `hope_training/supermimic_hope/tools/gate3/` |
| Supergate (offline batch evaluation) | `hope_training/supermimic_hope/tools/supergate/` |

You do not need the training checkpoint to run or deploy the policy, only to fine-tune from it. It holds the actor, the
averaged actor, the critic, the dynamics model and the optimizer states; its SHA-256 is
`1a4d63297d9dec4ebb5cf3673f99985ca06982ed6c39b61bacdb3515b21f40c6`. To download it on its own:

```bash
git lfs pull --include="hope_training/supermimic_hope/models/ft48_137000/*"
```

### The policy's contract

| Item | Value |
| --- | --- |
| Runner ABI | `ball_clock_110_v1`, `session_home_v1` side selection |
| Input / output | `obs` [1, 1100] = 10 frames of 110 values, oldest first / `actions` [1, 31]; 50 Hz |
| **Where the robot stands** | **0.58 m behind the table edge** (`x = -0.58`), so it strikes over the edge (`x = 0`) |
| Lateral reach from HOME | forehand -0.92 to -0.34 m, backhand -0.34 to +0.64 m |
| Forehand / backhand split | -0.34 m |
| Left hand | trained with the 0.847 kg gripper |
| `policy.onnx` SHA-256 | `95960aadddd527d32b7da25e271ba406838531ac088e0fd417e8dfc5829122d2` |

Use the 0.58 m position in simulation and on the robot. The repository's default Gate3 scene uses -0.50 m, which is not
the geometry this policy was trained for.

### Local environment used

We used this environment to train ft48 and run the checks in this guide. The versions were read from the machine on
2026-12-01. Other versions may work, but we have not tested them.

**Computer**

| Item | Version |
| --- | --- |
| Operating system | Ubuntu 24.04.5 LTS, kernel 6.8.0-149 |
| CPU / memory | AMD Ryzen 9 7950X (32 threads) / 124 GB |
| GPU | 2 x NVIDIA RTX 4090 (24 GB each), driver 580.178.04. A training run uses one GPU. |
| Containers | Distrobox 1.8.2.4 with Podman 4.9.3 |
| Git / Git LFS | 2.43.0 / 3.4.1 |

**Three environments**

| Use | Where it runs | Versions |
| --- | --- | --- |
| **Training**, evaluation, export and unit tests | Distrobox container `grasping` (image `docker.io/danielmunicio/omnidrones@sha256:825c2da0a5ff581a7009c4f2e0ac44b15e83490242de17b13093f872fe569db2`), Python at `/opt/drone_venv/bin/python` | Ubuntu 22.04.5, Python 3.11.15, PyTorch 2.7.0 (CUDA 12.8), NumPy 1.26.4, SciPy 1.17.1, onnx 1.20.1, TensorBoard 2.20.0, pytest 9.0.2, PyYAML 6.0.3 |
| Training simulator packages | `~/.local/share/hope-supermimic/deps` (from `requirements.txt`) | MuJoCo 3.5.0, MuJoCo-Warp 3.5.0.2, Warp 1.12.0, ONNX Runtime 1.23.2, GLFW 2.11.0, wandb 0.25.1 |
| **Gate3** build and runs, and the Supergate build | Distrobox container `hope` (image `quay.io/toolbx/ubuntu-toolbox:24.04`) | Ubuntu 24.04.5, ROS 2 Jazzy, GCC 13.3.0, CMake 3.28.3, Python 3.12.3, colcon-core 0.21.3, Eigen 3.4.0, yaml-cpp 0.8.0, AimRT 1.6.0, MuJoCo 3.1.6 (Gate3 simulator), ONNX Runtime C++ 1.19.2 |
| **Supergate** scoring | Python venv `.venv` in the repository root, run inside `hope` | Python 3.12.3, MuJoCo 4.0.1, NumPy 2.5.4, PyYAML 6.0.3 |

- **Keep them separate.** Training uses MuJoCo 3.5.0 and Supergate uses MuJoCo 4.0.1, so do not install both in the same
  Python environment.
- **Container names:** Gate3 and `score.sh` look for a container called `hope`. Set it up with the
  [Distrobox guide](../../../docs/DISTROBOX_SETUP.md). Training does not need a container called `grasping`; any Python
  with the packages above can be used.
- **Training Python:** `/opt/drone_venv` is included in the `grasping` image, with the Python packages listed above.
  Install only the simulator packages ([section 3.1](#31-environment)).
- **Run training commands in this setup** by entering the container first:

  ```bash
  distrobox enter grasping
  export SUPERMIMIC_PYTHON=/opt/drone_venv/bin/python
  export PATH=/opt/drone_venv/bin:$PATH          # so that `python` in this guide is this Python
  ```

## 2. Use the released policy

Get the files, then check the bundle:

```bash
git lfs install
git lfs pull --include="hope_training/whole_body_tracking/assets/wide_stroke_v26_urdf2_plane058_20261110/*"   # training only
export HOPE_ROOT="$(git rev-parse --show-toplevel)"
export HOPE_POLICY_DIR="$HOPE_ROOT/a3_deploy/a3_deploy_example/models/foxglove_policies/model137000/ft48_137000/policy"
sha256sum "$HOPE_POLICY_DIR/exported/policy.onnx"     # must be 95960aad...
```

- **Simulation:** build the stack once and run Gate3 ([section 5](#5-gate3)).
- **Robot:** follow the [field setup checklist](../../../docs/operations/field_setup_checklist.md) and
  [deployment guide](../../../docs/operations/deploy_and_gate3.md). Install the **whole** `ft48_137000` directory, not
  only the two policy files: it also holds the Planner parameters and the launcher. The directory's `manifest.json`
  lists the SHA-256 of every file. Complete the checklist's supervised acceptance before play, then tune the Planner
  as described next.

### 2.1 Tune the Planner on the real robot

The policy and the results in this guide work in **simulation**. The real robot, balls, table, motion capture and
delays differ from the simulator, so the same Planner values can make returns land long, short or in the net.
**Tune the Planner for each robot and venue.** Do not expect the simulation return rates on the robot without tuning.

First check that the robot stands 0.58 m behind the table edge, and that motion capture and clocks pass the field
checklist. Tuning cannot fix errors there. Then adjust these Planner settings. The defaults are in
`planner/model137000.json`:

| Setting | Default | What it changes | How to change it |
| --- | --- | --- | --- |
| `hit_speed_scale` | 1.0 | Scales the racket speed the Planner asks for. If returns land long, lower it; if they land short, raise it. Use small steps. | While running: `/hope/planner/set_hit_speed_scale` |
| `delta_t_flight` | 0.5 s | Requested time from the strike to the landing. It changes the path and speed of the return. | While running: `/hope/planner/set_flight_time` |
| `target_land_x`, `target_land_y` | 2.055, -0.7625 m | Where the Planner aims | In a site copy of the Planner JSON. Its SHA-256 is in `manifest.json`, so install the copy with a matching manifest (field checklist), then restart the whole robot session |
| Ball physics | PPQ004 | Predicted flight and bounce. If the predicted ball does not match the real one, recalibrate. Do not hide the error with the speed scale. | [Ball physics calibration](../../../docs/operations/ball_physics_calibration.md) |

The easiest way to change the first two settings is in the Foxglove Console: **Hit speed scale** and
**Return flight time (s)**. You can also use these commands while the Planner is running. They set the default values; replace the
number with the value you want to try:

```bash
ros2 service call /hope/planner/set_hit_speed_scale rcl_interfaces/srv/SetParametersAtomically \
  "{parameters: [{name: scale, value: {type: 3, double_value: 1.0}}]}"
ros2 service call /hope/planner/set_flight_time rcl_interfaces/srv/SetParametersAtomically \
  "{parameters: [{name: flight_time_s, value: {type: 3, double_value: 0.5}}]}"
```

- **Simulation and the robot use different Planner settings.** In Gate3, return spin is off, the side hysteresis is
  0.04 m, and the shared flight packetizer settings are used. The robot's ft48 profile turns return spin on, sets the
  hysteresis to 0, and can commit a ball before the net
  (`hope_ws/src/hope_planner_cpp/config/ft48_137000/model21800_flight_packetizer.yaml`). This is another reason to tune
  on the robot.
- **Change one setting at a time**, under supervision. Record the same kinds of balls before and after each change.
- **Values are saved:** changes made with these services go to `/var/lib/hope-lifecycle/ft48_137000_*.state` on the
  robot. After a restart, they override the JSON defaults. Write down the values you use at each venue.
- **Do not tune** `policy.onnx`, `deploy.yaml`, `x_hit`, the forehand / backhand split or the reach. They belong to the
  trained policy.
- See the [Planner README](../../../hope_ws/src/hope_planner_cpp/README.md#runtime-hit-speed-scale) for more detail.

## 3. Train

### 3.1 Environment

The exact versions are in [Local environment used](#local-environment-used). A run with the released settings needs a
24 GB GPU. The 6000 iterations that ended in the released checkpoint took 88 minutes on one
RTX 4090.

Install the simulator packages into their own directory. `train.py` adds it to the Python path, so your main
environment is left alone:

```bash
export HOPE_SUPERMIMIC_DEPS="$HOME/.local/share/hope-supermimic/deps"
python -m pip install --no-deps --target "$HOPE_SUPERMIMIC_DEPS" \
  -r hope_training/supermimic_hope/requirements.txt
python -m pip install onnx tensorboard pytest scipy pyyaml
```

If Python is not called `python`, set `SUPERMIMIC_PYTHON`, for example
`export SUPERMIMIC_PYTHON=/opt/drone_venv/bin/python`. `train_ft48.sh` uses it.

### 3.2 Start a run

Run a short test first. It checks the installation, not the quality of the policy:

```bash
cd hope_training/supermimic_hope
CUDA_VISIBLE_DEVICES=0 ./train_ft48.sh run_name=smoke num_envs=256 learn.batch=256 learn.wm_batch=256 \
  buffer_steps=100 wm_only_iterations=5 max_iterations=20 save_interval=10
```

Train from scratch with the released settings:

```bash
cd hope_training/supermimic_hope
CUDA_VISIBLE_DEVICES=0 ./train_ft48.sh run_name=my_run max_iterations=40000
```

Continue from a checkpoint. `max_iterations` is the final iteration number, **not** the number to add. This example
trains from 137000 to 140000:

```bash
cd hope_training/supermimic_hope
CUDA_VISIBLE_DEVICES=0 ./train_ft48.sh run_name=my_finetune \
  resume=models/ft48_137000/model_137000.pt max_iterations=140000
```

Any setting can be added as `key=value`, and yours override the recipe. Lists use JSON, for example
`"task.stand_x=[-0.01,0.10]"`. An unknown setting name stops the run.

Output goes to `logs/supermimic/<time>_<run_name>/`: `config.json`, `metrics.jsonl`, `physics_receipt.json`,
`tensorboard/`, and `model_<N>.pt` every 1000 iterations.

### 3.3 The recipe

`train_ft48.sh` changes these settings from the defaults:

| Setting | Value | Purpose |
| --- | --- | --- |
| `num_envs`, `learn.batch` | 4096, 2048 | fits a 24 GB GPU |
| `ema_decay` | 0.999 | average of the actor weights, which is the exported policy |
| `task.extra_bank` | v1 question bank | strokes as the Planner commands them, announced late |
| `task.extra_probability` | 0.6 | 60% of balls come from this bank |
| `task.side_bounds` | [-0.68, -0.34, 0.44] | step forehand, forehand / backhand split, step backhand (m) |
| `task.stand_x` | [-0.01, 0.10] | spread of the start position (m) |
| `task.feet_slip` | 0.0 | off: it caused the trunk to swing after a rally |
| `task.direct_rate_zero_at_limit` | false | the reference motion as it was when ft48 was trained (see below) |

- **Same training code:** main's trainer gained options after ft48. They are off by default, except one change to the
  reference motion near joint limits. `task.direct_rate_zero_at_limit=false` turns that change off, and
  `train_ft48.sh` sets it. With it, 400 control steps of 512 robots replayed from the same states gave results
  bit-identical to the code ft48 was trained with: observations, rewards, references and evaluation metrics. The
  policy update was not compared. After ft48, main also changed the landing-time calculation to keep its gradient
  finite; the landing values in the replay did not change.
- **Where ft48 came from:** it was fine-tuned in several steps, not trained from scratch in one run. The last recorded
  steps used the v1 question bank: ft39 107000 → ft40 113000 → ft42 119000 → ft44 122000 → ft46 125000 → ft47 131000 →
  **ft48 137000**. ft46 and ft47 added the settings for short-notice balls; ft48 used ft47's settings unchanged.
  **A single run from scratch with this recipe has not been tested**, so do not expect it to reproduce ft48.

## 4. Evaluate and export your checkpoint

```bash
cd hope_training/supermimic_hope
CKPT=logs/supermimic/<run>/model_<N>.pt

# Hit rate and errors per stroke, in the training simulator. Always use the same options to compare checkpoints.
python evaluate.py $CKPT device=cuda:0 num_envs=1024 steps=3000 \
  contact=elliptic handoff=1 plane=0.6 extra=0.6

# Watch it: writes play_<N>.mp4, or add viewer=1 for a window
python play.py $CKPT device=cuda:0

# Fail (exit code 1) if your checkpoint hits worse than a baseline scored with the same options
python tools/check_hitting.py <your evaluation.json> <baseline evaluation.json>

# Build the two deployment files and check the ONNX against the checkpoint
python tools/build_bundle.py $CKPT bundles/my_policy
```

- **Use the averaged actor:** `evaluate.py` and `build_bundle.py` do so by default. Single checkpoints swing widely.
- **What `build_bundle.py` does:** it takes the Runner contract and reference clips from the released bundle and
  replaces the actor. It stops if the history length, network shape, motion set or forehand / backhand split differs.
  It does **not** check the strike plane or reach, so a policy for another geometry needs its own template
  (`template=<policy dir>`). Rebuilding from ft48's checkpoint gives the
  released `policy.onnx` byte for byte if its folder is named `2026-11-21_08-01-00_ft48_urgent`, the original run.
  From `models/ft48_137000/` only the `run_path` metadata entry (the folder's name) differs; the weights are the same.
- **What it does not make:** `planner/`, the launcher, `manifest.json` and the receive-only marker. Test the two files
  in Gate3 and Supergate first. To install them on a robot, prepare a full release directory as the
  [field setup checklist](../../../docs/operations/field_setup_checklist.md) describes. Never replace the files inside
  `ft48_137000/`, because its manifest would no longer match.
- **`export.py`:** writes a plain ONNX without the Runner contract. It is not a deployment bundle.

## 5. Gate3

Gate3 runs the real Runner and Planner against simulated balls.

### 5.1 Build once

Follow sections 2 and 3 of the [deployment guide](../../../docs/operations/deploy_and_gate3.md) to build the x86 Runner
package, the ROS workspace and the MuJoCo simulator in the `hope` container. Use the `HOPE_POLICY_DIR` from
[section 2](#2-use-the-released-policy). Then set the paths and check that the Runner loads the policy:

```bash
./run_gate3.sh --configure \
  --runner-dist "$HOPE_ROOT/a3_deploy/a3_deploy_example/dist/a3_deploy_x86_64" \
  --sim-install "$HOPE_ROOT/a3_deploy/A3_MuJoCo_Sim/aimrt_mujoco_sim/cmake-build-gate3-current/install" \
  --hope-ws "$HOPE_ROOT/hope_ws"
./run_gate3.sh --policy-dir "$HOPE_POLICY_DIR" --check      # ends with POLICY_CHECK_PASS
```

### 5.2 Run the scenes

Every scene here sets `station_x: -0.58`. Without that line, a scene puts the robot at -0.50 m.

```bash
SCENES=hope_training/supermimic_hope/tools/gate3/scenarios
OUT=$HOME/gate3_ft48                                          # each --output directory must be new

./run_gate3.sh --policy-dir "$HOPE_POLICY_DIR" --scenario $SCENES/fixed-home-station058.yaml --balls 100 --headless --output $OUT/standard
./run_gate3.sh --policy-dir "$HOPE_POLICY_DIR" --scenario $SCENES/steps_station058.yaml      --headless --output $OUT/steps
./run_gate3.sh --policy-dir "$HOPE_POLICY_DIR" --scenario $SCENES/fast_station058.yaml       --headless --output $OUT/fast
./run_gate3.sh --policy-dir "$HOPE_POLICY_DIR" --scenario $SCENES/ball_paths_station058.yaml --headless --output $OUT/paths
```

To watch a run, use `--viewer` instead of `--headless`. To test your own policy, pass
`--policy-dir /absolute/path/to/bundles/my_policy`. Runs cannot overlap, and a busy computer can spoil the result, so
do not run heavy jobs at the same time.

### 5.3 Read the results

```bash
T=hope_training/supermimic_hope/tools/gate3
python3 $T/summarize.py $OUT/standard $OUT/steps $OUT/fast $OUT/paths   # contacts, legal returns, falls
python3 $T/limits.py $OUT/steps $OUT/fast                               # torque, joint limits, reversals
python3 $T/steps.py $OUT/steps                                          # stand or step, ball by ball
python3 $T/by_serve.py $OUT/paths --kinds $SCENES/ball_paths_station058.json
python3 $T/feet.py $OUT/standard; python3 $T/lean.py $OUT/standard      # feet and sideways lean
```

**To measure returns, use `summarize.py`: contacts, legal returns and falls. These numbers do not replace Gate3
certification, and ft48 has not passed it.** Some of the stricter posture checks were written for an older one-stroke
policy. Because ft48 does not meet them, **`certification_pass=false` and exit code 1 are expected**, even when every
ball is returned. Read the checks in `console.log` before ignoring a failure: a failure can also be a real problem.

### 5.4 Reference results

These are **simulation** results. On the real robot, [tune the Planner](#21-tune-the-planner-on-the-real-robot) first.

Released `ft48_137000` bundle, robot at -0.58 m, 100 balls per scene. "This release" was measured on 2026-12-01 with
the code in this release. "Earlier setup" was measured on 2026-11-21, when ft48 finished training, with an older
Runner and Planner (main `81e606a0c` plus patches). Compare them with that difference in mind.

| Scene | This release: contacts / legal returns / falls | Earlier setup: contacts / legal returns / falls |
| --- | --- | --- |
| Standard (`fixed-home-station058`) | 100 / 100 / 0 * | 100 / 100 / 0 |
| Steps (`steps_station058`) | 98 / 96 / 0 | 97 / 97 / 0 |
| Fast balls (`fast_station058`) | not run | 98 / 88 / 0 |
| Ball paths (`ball_paths_station058`) | not run | - |

\* Measured before Gate3's y filter was turned off. The filter let all 100 balls through, so it did not affect this run.

Steps scene in this release, by stroke. A step means that a foot lifted more than 2 cm:

| Stroke | Balls | Stepped | Contacts | Legal returns |
| --- | --- | --- | --- | --- |
| Stand (forehand and backhand) | 39 | 0 | 39 | 39 |
| Step forehand | 30 | 30 | 28 | 28 |
| Step backhand | 31 | 27 | 31 | 29 |

On step balls, the pelvis moved about 9 cm sideways. The four step backhands not counted as steps were all balls at
+0.47 m. For that group, the average foot lift was 2.0 cm and the pelvis moved 8.8 cm.

## 6. Supergate

Supergate is an offline test that plays many balls at once. It uses its own pinned Planner, so its score is not the
same as Gate3's. The same bundle gives the same score every time.

> Checked on 2026-12-21: the branch `codex/supergate-tools-20261113` is not in this repository, so the commands below cannot be run for now. Deployment, training and Gate3 do not need Supergate.

```bash
# Once, from the repository root. The Supergate sources come from this branch:
git fetch origin codex/supergate-tools-20261113

# Once. The Python must have a MuJoCo that includes mujoco/mjbatch.h (tested with 4.0.1)
python3 -m venv .venv && .venv/bin/pip install mujoco==4.0.1 numpy pyyaml
PKG=hope_training/supermimic_hope
distrobox enter hope -- $PKG/tools/supergate/assemble.sh $PKG/logs/supergate/tree
.venv/bin/python $PKG/tools/supergate/make_ready_state.py \
  --tree $PKG/logs/supergate/tree --out $PKG/logs/supergate/ready_stand.npz

# Score a bundle (1200 balls), then look at the torque it asks for
$PKG/tools/supergate/score.sh "$HOPE_POLICY_DIR" main 12 $PKG/logs/supergate/scores/ft48_main
python3 $PKG/tools/supergate/torque.py $PKG/logs/supergate/scores/ft48_main
```

`assemble.sh` needs the ONNX Runtime that `a3_deploy/a3_deploy_example/setup_a3_env.sh` installs. Build Gate3 first
([section 5.1](#51-build-once)) and it will be there. `score.sh` puts the robot at -0.58 m with the gripper and uses
ft48's reach and split. Set `SUPERGATE_PYTHON` to use another interpreter for both scripts.

Result on the `main` suite (2026-12-01): **980 / 1200 legal returns (81.7%)**, 1156 contacts, 0 falls. This matches
the result recorded on 2026-11-21. Balls faster than 4 m/s: 66.7% of the 324 in the coverage cells. Balls announced
less than 0.30 s ahead: 67.7% of 378.

## 7. Unit tests

```bash
cd hope_training/supermimic_hope
PYTHONPATH="$HOPE_SUPERMIMIC_DEPS" CUDA_VISIBLE_DEVICES= python -m pytest -q tests
cd ../..
python -m pytest -q a3_deploy/a3_deploy_example/scripts/tests/test_run_gate3.py
```

`tests/test_release.py` checks that `train_ft48.sh` gives the settings in `configs/ft48_137000.json`, that the question
bank is the released file, and that `build_bundle.py` replaces the whole network.

## 8. Known limits

- **Motor torque:** in Supergate `main`, 42.9% of strokes asked at least one motor for its torque limit or more (77%
  of those announced less than 0.30 s ahead, 21.8% of those announced at least 0.36 s ahead). The simulator cuts
  torque at the limit, so simulation scores do not show that the motors can do this. Start with slower balls on the
  robot, watch motor load and temperature, and follow the robot's safety limits.
- **Joint limits:** in the Gate3 steps scene, the waist roll joint went up to 0.019 rad past its hard limit. In total,
  some joint was past its limit for 84 control ticks.
- **Fast balls:** fast balls and balls announced late are the weakest part of the policy.
- **Gate3 coverage:** the fast-ball and ball-path scenes were not run on this release.
- **Certification:** ft48 has not passed Gate3 certification.
- **Robot position:** only the 0.58 m position has been tested.
- **Real robot:** all results in this guide are from simulation. On the real robot,
  [tune the Planner](#21-tune-the-planner-on-the-real-robot) and test under supervision.

## 9. Troubleshooting

| Problem | Cause and fix |
| --- | --- |
| Gate3: no ball is played, `pp_planner_debug.csv` says `physics_fit_diverged` | The Planner did not load `return_physics.yaml`, so it has no gravity. Use this release's `pp_gate3_rally.sh`, which loads it. The Runner may also show `session_home_mismatch`; that is a result of the same problem. |
| The robot never steps to far balls, and `pp_planner_debug.csv` says `ball_y_filter_observed_outside` | The Planner's venue filter (`ball_y_filter`, table y -1.30 to -0.554) drops the far balls. This release's Gate3 turns it off. The ft48 Planner profile for the robot (`planner/model137000.json`) also has it off, but a setting saved on the robot computer takes priority, so check it there. |
| `setup_a3_env.sh` cannot download ONNX Runtime 1.19.2 | On 2026-12-01 the GitHub download returned 404 on our test machine. Put the Linux x64 1.19.2 package in `a3_deploy/a3_deploy_example/thirdparty/onnxruntime/onnxruntime-linux-x64-1.19.2/` and run the script again; it then skips the download. |
| Loading `physical_tuple_bank.npz` or `model_137000.pt` fails, or the file is 134 bytes | It is still a Git LFS pointer. Run the `git lfs pull` command in section 2 (question bank) or section 1 (checkpoint). |
| `No module named 'mujoco'` in the tests | Set `PYTHONPATH="$HOPE_SUPERMIMIC_DEPS"`. |
| `A3 MJCF changed` when training starts | The robot model differs from the one ft48 was trained on. Do not skip the check: validate the new model first. |
| Out of GPU memory | Lower `num_envs`, `learn.batch` and `buffer_steps`. This is no longer the released setup. |
| Gate3: `another unified Gate3 run owns the simulator` | Another run is active. Wait for it to finish. |

## 10. Design notes

The other dated files in this directory record why the settings were chosen. They describe older checkpoints, and
some of their commands and file names are no longer current. For commands, use this guide.
