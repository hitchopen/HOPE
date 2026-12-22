#!/usr/bin/env bash
# SuperMimic v1.0: the training recipe of ft48_137000. Author: dongc1.
#
#   ./train_ft48.sh run_name=my_run                                          # from scratch
#   ./train_ft48.sh resume=/path/to/model_131000.pt max_iterations=137000    # continue a checkpoint
#
# Everything below differs from TrainCfg's defaults; all other settings are the defaults. The complete settings of
# the released run are in configs/ft48_137000.json, and tests/test_release.py checks that this script gives them.
# Arguments are appended, so they override the recipe. Pick the GPU with CUDA_VISIBLE_DEVICES and the interpreter
# with SUPERMIMIC_PYTHON (default: python). max_iterations is the total, counted from the resumed checkpoint's
# own iteration, not the number of iterations to add.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
exec "${SUPERMIMIC_PYTHON:-python}" train.py \
  num_envs=4096 learn.batch=2048 ema_decay=0.999 \
  run_name=ft48_recipe \
  task.extra_bank=assets/general_questions_v1_g1234_urdf2_home058_split034.npz \
  task.extra_probability=0.6 \
  "task.side_bounds=[-0.68,-0.34,0.44]" \
  "task.stand_x=[-0.01,0.10]" \
  task.feet_slip=0.0 \
  task.direct_rate_zero_at_limit=false \
  "$@"
