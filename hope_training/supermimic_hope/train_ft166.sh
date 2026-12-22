#!/usr/bin/env bash
# The training recipe of ft166_196000. Author: dongc1.
#
#   ./train_ft166.sh resume=models/ft166_196000/model_196000.pt run_name=my_finetune max_iterations=199000
#   ./train_ft166.sh run_name=my_run max_iterations=40000                      # from scratch (never tried)
#
# Everything below differs from TrainCfg's defaults; all other settings are the defaults. The complete settings of
# the released run are in configs/ft166_196000.json, and tests/test_release.py checks that this script gives them.
# Arguments are appended, so they override the recipe. Pick the GPU with CUDA_VISIBLE_DEVICES and the interpreter
# with SUPERMIMIC_PYTHON (default: python). max_iterations is the total, counted from the resumed checkpoint's
# own iteration, not the number of iterations to add.
#
# ft166 is ft165 at iteration 195000 plus one change, task.arm_rest=2.0, taken 1000 iterations later.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
args=(
  num_envs=4096 learn.batch=2048 ema_decay=0.999
  run_name=ft166_recipe
  # The questions: Planner commands, the four families' borders, the starting place
  task.extra_bank=assets/general_questions_v1_g1234_urdf2_home058_split034_steady1_twist095_straight_jamclip4.npz
  task.extra_probability=0.6 task.extra_balance=0.5
  "task.side_bounds=[-0.68,-0.34,0.44]" "task.stand_x=[-0.01,0.10]"
  # Balls close to the body: a step to the right and a backhand
  "task.jam_bounds=[-0.34,-0.22]" task.jam_clip=assets/backhand_right_step_20261203.npz task.step_reach=2.0
  # The robot: arm commands one tick late, late mocap poses, joints and arm mass as identified on it
  task.arm_delay_probability=1.0 "task.mocap_delay_ticks=[0,5]"
  sim.actuator_fit=assets/actuators/fit8e_train.json "sim.actuator_blend=[0.3,1.3]" sim.actuator_nominal=1.0
  "sim.right_arm_mass_scale=[0.78,1.0]" sim.right_arm_mass_nominal=0.82
  # The stroke: reference, feedforward, racket and landing
  "task.extra_cruise_s=[0.0,0.04]" task.extra_cruise_step=0.0 task.extra_cruise_taper=true task.extra_cruise_brake=1.0
  task.extra_front_load=1.5 task.extra_front_smooth=0.1
  task.extra_urgent_load=1.5 task.extra_urgent_smooth=0.02 "task.extra_urgent_notice=[0.30,0.40]"
  task.direct_waist_roll=1.0 task.direct_rate_zero_at_limit=false
  task.racket_blade=2.0 task.racket_steady=2.0 task.racket_steady_step=0.0
  task.landing=4.0 task.landing_fine_std=0.07
  task.torque_limit=-10.0 task.torque_limit_margin=0.8 task.torque_limit_step=0.0
  # The wait between strokes
  task.hold_still=2.0 task.hold_still_hold_only=true task.arm_rest=2.0 task.feet_slip=0.0
)
exec "${SUPERMIMIC_PYTHON:-python}" train.py "${args[@]}" "$@"
