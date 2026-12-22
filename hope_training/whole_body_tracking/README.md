# model_14600 training task

This directory documents the Isaac Lab baseline. For FT48 or FT166 checkpoints, fine-tuning and Gate3, use [SuperMimic](../supermimic_hope/README.md). The [FT166 tilt selection](../../foxglove/extensions/hope-a3-console/README.md#body-tilt) belongs to the field Runner and does not change this task's observations.

The baseline uses `HOPEPingPong` with `ppo` (named `ppo_quiet` in the source branch) from `origin/main_improve@2b14b76d184643320c158ad938ab3cf6ba8a1624`. The stationary PPQ004 recipe below selects `HOPEPingPongStationaryRally` with `ppo_balanced_hold` under the same Gym registration.
The task YAML is the flattened `HOPEPingPong -> HOPEPingPongQuiet ->
HOPEPingPongTaskReference` inheritance chain, with all values unchanged.
It exactly matches the resolved task embedded in the archived model_14600 ONNX.

- Gym ID: `HOPE-HitterPingPong-AgibotA3-v0`.
- Recipe: `continuous_rally_sim2real_v3`, revision 3.
- Reward: `actual_task_pose_v6_1_hard_stop_clearance`.
- Actor/action: 110 observations, 31 actions, 50 Hz.
- Recipe source: [task YAML](cfg/task/HOPEPingPong.yaml).
- Algorithm: [PPO YAML](cfg/algo/ppo.yaml).
- Identity evidence: [policy provenance](docs/model_14600_training_provenance.json).
- Baseline export: [archived model_14600 policy](https://github.com/hitchopen/HOPE/blob/27dedcd580f0b84043b8d617949e5be5424018f6/hope_training/whole_body_tracking/checkpoints/policy.onnx),
  [deploy.yaml](checkpoints/deploy.yaml) and
  [actor parity samples](checkpoints/actor_parity.txt).

The `checkpoints/` directory holds the baseline metadata and parity samples.
The linked historical revision contains the original actor. Their hashes are recorded in the provenance
receipt above.

Both `cfg/train.yaml` and `cfg/play.yaml` select this task and algorithm by
default. The shared ancestor configurations, MDP functions and robot/table
utilities remain dependencies; other runnable task registrations and YAMLs
have been removed.

Enter the existing `grasping` environment, deactivate Conda base if active,
and source the local setup before training. To use the selected task with the
recorded run's 6144 environments, 30000-iteration limit and seed 1:

```bash
cd "$HOME/workspace/HOPE/hope_training/whole_body_tracking"
source setup_train_env.sh
hope_isaac_py scripts/train.py task=HOPEPingPong algo=ppo num_envs=6144 max_iterations=30000 headless=true device=cuda:0 seed=1 run_name=model14600_task_reference checkpoint_path=null warm_start_actor_checkpoint=null
```

The command starts a fresh training run. A local smoke test on 2026-10-13 used
`task=HOPEPingPong algo=ppo num_envs=64 max_iterations=3`: all three PPO updates
completed (12,288 transitions), the process exited successfully, and the saved
actor weights changed with finite model and optimizer tensors. This verifies
the short training path, not convergence or the full 6144-environment run.
The supplied download contains ONNX/deploy/parity files, not a resumable training
checkpoint. Task equality does not prove an identical optimizer, simulator
state, or reproducible final policy weights.

The required forehand/backhand motion files are included under
`../motions/preprocessed/`. The prepared A3 Isaac asset remains local; to
prepare it from this checkout's vendor package, run
`hope_isaac_py scripts/prepare_a3_isaac_asset.py`, then pass `--check` to verify.
Existing local training logs and outputs are retained separately from source.

## PPQ004 / 3star stationary rally

Select `HOPEPingPongStationaryRally` with `ppo_balanced_hold` to train the
fixed-station, wide-reach recipe from scratch. The standalone task and algorithm
configs preserve the resolved values from `main_improve_2@9c4d6366a`; the default
`HOPEPingPong` / `ppo` recipe remains available.

From `hope_training/whole_body_tracking` inside the Isaac environment:

```bash
if [[ -n "${CONDA_PREFIX:-}" ]]; then
  conda deactivate
fi
source setup_train_env.sh

hope_isaac_py scripts/train.py \
  task=HOPEPingPongStationaryRally \
  algo=ppo_balanced_hold \
  headless=true \
  device=cuda:0 \
  num_envs=6144 \
  max_iterations=30000 \
  seed=0 \
  checkpoint_path=null \
  warm_start_actor_checkpoint=null \
  run_name=stationary_reach_ppq004_generalization_scratch
```

The task automatically selects the revision-21 question bank and its pinned
PPQ004 physics profile. All three bank splits ship as ordinary Git blobs; see
[the bank receipt and coverage notes](assets/stationary_reach_v4_ppq004_generalization_20261022/README.md).
A stale `HOPE_BALL_PHYSICS_YAML` does not override this task's profile.

The actor/action dimensions remain 110/31. HOLD uses the supplied B_32_5_K20
reference as its action default; direct temporal actor refinement is disabled,
while physical command-smoothing costs remain in PPO rewards. Training and
export support here do not qualify a checkpoint for hardware or change Planner,
Runner, Foxglove, HOME handling, or deployment model selection.
