#!/usr/bin/env bash
# The training recipe of ft224_209000. Author: dongc1.
#
#   ./train_ft224.sh resume=models/ft224_209000/model_209000.pt run_name=my_finetune max_iterations=211000
#   ./train_ft224.sh wm_refit_iterations=300 resume=lineage/ft200_205000/model_205000.pt max_iterations=209000   # ft224 again
#
# Everything below differs from TrainCfg's defaults; all other settings are the defaults. The complete settings of
# the released run are in configs/ft224_209000.json, and tests/test_release.py checks that this script gives them.
# Arguments are appended, so they override the recipe. Pick the GPU with CUDA_VISIBLE_DEVICES and the interpreter
# with SUPERMIMIC_PYTHON (default: python). max_iterations is the total, counted from the resumed checkpoint's
# own iteration, not the number of iterations to add.
#
# wm_refit_iterations=300 (the dynamics model is fitted again before the policy trains) is needed where the resumed
# checkpoint was trained without push forces, as ft200_205000 was. Continuing ft224 itself does not need it.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
args=(
  num_envs=4096 learn.batch=2048 ema_decay=0.999 seed=1
  run_name=ft224_recipe
  # The questions: Planner commands, the four families' borders, the starting place
  task.extra_bank=assets/general_questions_v1_g1234_urdf2_home058_split034_steady1_twist095_straight_jamclip4_wide46_seam130_fhrates.npz
  task.extra_probability=0.6 task.extra_balance=0.5
  "task.side_bounds=[-0.68,-0.46,0.44]" "task.stand_x=[-0.01,0.10]"
  # Balls close to the body: a step to the right and a backhand
  "task.jam_bounds=[-0.46,-0.22]" task.jam_clip=assets/backhand_right_step_20261203.npz task.step_reach=2.0
  # The robot: arm commands one tick late, late mocap poses, joint state up to 12 ms old, joints and arm mass as identified
  task.arm_delay_probability=1.0 "task.mocap_delay_ticks=[0,5]" sim.state_snapshots=true "task.state_age_s=[0.0,0.012]"
  sim.actuator_fit=assets/actuators/fit8e_train.json "sim.actuator_blend=[0.3,1.3]" sim.actuator_nominal=1.0
  "sim.right_arm_mass_scale=[0.78,1.0]" sim.right_arm_mass_nominal=0.82
  # The attitude: roll and pitch from the pelvis IMU in every episode, noise on the gravity vector; heading from the mocap
  task.imu_tilt_probability=1.0 task.imu_gravity_noise=0.05 "task.imu_tilt_drift=[0.0,0.0]"
  "task.mocap_rpy_bias=[0.0,0.0,0.008727]" "task.mocap_rpy_noise=[0.0,0.0,0.005236]"
  # The stroke: reference, feedforward, racket and landing
  "task.extra_cruise_s=[0.0,0.04]" task.extra_cruise_step=0.0 task.extra_cruise_taper=true task.extra_cruise_brake=1.0
  task.extra_front_load=1.5 task.extra_front_smooth=0.1
  task.extra_urgent_load=1.5 task.extra_urgent_smooth=0.02 "task.extra_urgent_notice=[0.30,0.40]"
  task.direct_waist_roll=1.0 task.direct_rate_zero_at_limit=false
  task.racket_blade=2.0 task.racket_steady=2.0 task.racket_steady_step=0.0 task.racket_swing=2.0
  task.landing=4.0 task.landing_fine_std=0.07
  task.torque_limit=-15.0 task.torque_limit_margin=0.8 task.torque_limit_step=0.0
  # The wait between strokes: still, upright, arms at rest, also with quiet sensors, a turned stance or a hand pushing
  task.hold_still=2.0 task.hold_still_hold_only=true task.arm_rest=2.0 task.arm_rest_return_s=1.0 task.feet_slip=0.0
  task.quiet_probability=0.3 task.quiet_noise=0.1 task.hold_action_slow=-100.0
  task.stance_turn_rate=1.0 task.stance_turn=0.30 task.stance_turn_limit=0.40 task.stance_turn_speed=0.25 task.stance_turn_return=true
  task.hold_upright=1.0 task.hold_upright_std=0.03 task.push_force_rate=0.2
)
exec "${SUPERMIMIC_PYTHON:-python}" train.py "${args[@]}" "$@"
