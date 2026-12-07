# Four-stroke SuperMimic for the HOPE A3

`final_35866.pt` is a resumable, four-stroke table-tennis policy trained from random initialization on one RTX 4090. In a continuous fixed-HOME MuJoCo trial, the robot contacted all 100 serves, returned 99 legally and recorded zero falls. The formal Gate3 verdict was **FAIL**. The sections below describe the training inputs, how to load the checkpoint, and how to interpret that trial. [Checkpoint][ckpt] · [100-ball video][video] · [Per-ball report][balls]

## What the policy learns

The reference library contains standing forehand, standing backhand, stepping forehand and stepping backhand strokes. Training draws a physical question from the bank for the sampled stroke. The policy receives the predicted intercept position, requested racket velocity and countdown. The trainer reads the notice for that row, rounds it up to a 20 ms control tick and aligns the reference to the strike. The late-notice augmentation can shorten the countdown to a time between 0.46 s and the admission threshold for that stroke. The run used the primary bank with rush sampling disabled. [Task implementation](supermimic_hope/core/task.py) · [Training assets][assets]

| Stroke | Minimum notice for admission | Full reference preparation | Late-notice sampling probability |
| --- | ---: | ---: | ---: |
| Standing forehand | 0.50 s | 0.58 s | 0% |
| Standing backhand | 0.60 s | 0.72 s | 30% |
| Stepping forehand | 0.58 s | 0.86 s | 30% |
| Stepping backhand | 0.64 s | 0.96 s | 30% |

Two MLPs act together every 20 ms. The upper-body network reads the racket target and produces arm commands. The lower-body network reads the station target and the upper-body command for that same tick, then produces waist and leg commands. Both use ten frames of body feedback and share a full-body dynamics model and a team critic. During imagined rollouts, each actor receives the shared rewards, the full value of its own local rewards and half the other body's local rewards. The critic learns the full team return. [Actor](supermimic_hope/core/nets.py) · [Reward and update logic](supermimic_hope/core/learners.py)

## Training settings

| Setting | Recorded value |
| --- | --- |
| Run | `supermimic-long-a050-s17-20261124-01` · seed 17 · 6,144 MuJoCo-Warp environments |
| Actor | `dual_body_mlp_v1` · hidden widths 2048, 1024, 512, 256 per branch · `body_reward_alpha=0.5` |
| Dynamics and critic | Dynamics widths 2048, 2048, 2048 · critic widths 256, 128 |
| Imagination and replay | 32 imagined steps · policy batch 1024 · replay capacity 640 vector steps · 64 warmup steps |
| World-model update | First 200 iterations train dynamics alone · window 8 · 10 batches of 2048 |
| Optimization | Adam · initial learning rate 0.0002 · discount 0.99 · GAE lambda 0.95 · 0.4 updates per collected vector step |
| Collection and export | Action noise 0.1 · actor EMA decay 0.99 · CUDA graph capture enabled · mixed precision disabled |

Training stopped at a completed iteration boundary after 35,866 updates of the training loop and 89,729 vector steps. The original training base was `f3b4e809ab084d05b7019b811785c4aa9354086d`. This package includes the archived trainer with the final-checkpoint and stop-request handling. [Original launch command][command] · [Full configuration][config] · [Training curves][curves] · [Original source revision][source]

## Load the model and reproduce the recipe

From the repository root, use Bash, Git LFS, Python 3.10 and a CUDA-compatible driver. The recorded Linux environment used CUDA PyTorch 2.11.0+cu128. The verifier runs on CPU. [Recorded package versions][packages]

```bash
ROOT="$(pwd -P)"
ARCHIVE="$ROOT/docs/worklog/evidence/supermimic-4090-a050-s17-35866"
BANK=hope_training/whole_body_tracking/assets/wide_stroke_v26_urdf2_plane058_20261110/physical_tuple_bank.npz
ART=docs/worklog/evidence/supermimic-4090-a050-s17-35866
git lfs pull --include="$BANK,$ART/checkpoint/final_35866.pt,$ART/gate3/policy.onnx" --exclude=""
python3.10 -m venv .venv-supermimic
source .venv-supermimic/bin/activate
python -m pip install torch==2.11.0+cu128 --index-url https://download.pytorch.org/whl/cu128
python -m pip install -r hope_training/supermimic_hope/requirements.txt
CKPT="$ARCHIVE/checkpoint/final_35866.pt"
printf '%s  %s\n' a34af2d6d80264b6c0267e4f108a2747415e26f317dfdfc2d2dbb8d9ef104364 "$CKPT" | sha256sum -c -
python "$ARCHIVE/code/checkpoint.py" "$CKPT" supermimic-long-a050-s17-20261124-01 35866
```

To exercise the training path with the archived weights, run one update in the same shell. The recipe sets the architecture and all launch overrides. `max_iterations` is an absolute end iteration. The trainer restores the networks, EMA, normalizers and optimizer states and collects fresh simulator transitions to refill replay. This example uses the original 6,144-environment configuration. [Archived one-update verification][resume]

```bash
cd "$ROOT/hope_training/supermimic_hope"
source "$ARCHIVE/code/recipe.sh"
RUN="resume-35866-$(date -u +%Y%m%dT%H%M%SZ)"
python train.py "${supermimic_args[@]}" "resume=$CKPT" "run_name=$RUN" \
  "out=$ROOT/.supermimic-runs/$RUN" max_iterations=35867 log_interval=1
```

For a fresh run, use the same recipe with a new run name and output directory. Omit `resume` and set `max_iterations=35866` for the original training budget. The ONNX export uses the EMA actor with a 1,100-value observation history. [ONNX policy][onnx] · [Deployment configuration][deploy]

## Gate3 evaluation

| Continuous simulated trial | Contacts | Legal returns | Falls | Formal verdict |
| --- | ---: | ---: | ---: | --- |
| [Fixed HOME, 100 serves][fixed] | 100/100 | 99/100 | 0 | FAIL |
| [26 serves, simulation-local flight IDs][baseline] | 26/26 | 25/26 | 0 | FAIL |
| [26 serves, earlier commit and natural-tail preemption][preempt] | 26/26 | 26/26 | 0 | FAIL |

In the 100-ball trial, 30/30 forehands and 69/70 backhands landed legally. Shot 1 made contact and missed a legal landing. The simulator recorded complete physical trajectories, but the formal report could not join the runner's persistent Planner IDs to the simulator's shot IDs. The original Gate3 trials used native runtime revision `756918a` with the archived compatibility patches. The earlier-commit trial also used a different packetizer configuration. The archive contains the build commands, patch variants and flight telemetry needed to replay those evaluations. [Original Gate3 archive][archive]

The standalone training port derives from `dongc1/nohope` at `9f76d2d`. The SuperMimic license notices are included in [licenses/](licenses/).

[assets]: ../whole_body_tracking/assets/wide_stroke_v26_urdf2_plane058_20261110
[ckpt]: ../../docs/worklog/evidence/supermimic-4090-a050-s17-35866/checkpoint/final_35866.pt
[video]: ../../docs/worklog/evidence/supermimic-4090-a050-s17-35866/gate3/fixed-home-100/gate3_100_balls_60fps.mp4
[balls]: ../../docs/worklog/evidence/supermimic-4090-a050-s17-35866/gate3/fixed-home-100/pp_physical_ball_report.json
[command]: ../../docs/worklog/evidence/supermimic-4090-a050-s17-35866/training/command.sh
[config]: ../../docs/worklog/evidence/supermimic-4090-a050-s17-35866/training/config.json
[curves]: ../../docs/worklog/evidence/supermimic-4090-a050-s17-35866/figures/training-curves.png
[source]: https://github.com/1786089174zth-cell/HOPE/commit/f3b4e809ab084d05b7019b811785c4aa9354086d
[packages]: ../../docs/worklog/evidence/supermimic-4090-a050-s17-35866/training/python-packages.txt
[resume]: ../../docs/worklog/evidence/supermimic-4090-a050-s17-35866/checkpoint/resume_35866_to_35867.json
[onnx]: ../../docs/worklog/evidence/supermimic-4090-a050-s17-35866/gate3/policy.onnx
[deploy]: ../../docs/worklog/evidence/supermimic-4090-a050-s17-35866/gate3/deploy.yaml
[fixed]: ../../docs/worklog/evidence/supermimic-4090-a050-s17-35866/gate3/fixed-home-100/physical_summary.json
[baseline]: ../../docs/worklog/evidence/supermimic-4090-a050-s17-35866/gate3/gate3-baseline/physical_summary.json
[preempt]: ../../docs/worklog/evidence/supermimic-4090-a050-s17-35866/gate3/gate3-preempt/physical_summary.json
[archive]: https://github.com/1786089174zth-cell/HOPE/tree/ec94dcece51e5d5baaceaa26afef077b61662047/docs/worklog/evidence/supermimic-4090-a050-s17-35866
