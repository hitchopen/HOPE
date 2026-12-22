"""Four-stroke ping-pong rally task, standalone (no Isaac).

The exogenous side of the HOPE task is reproduced from its data assets and
clocks (``docs/spec`` references are to the Isaac task this mirrors):

* questions: rows of the physical tuple bank whose arm teacher is qualified,
  25% per family (stand/step x forehand/backhand), 35% from the deploy-plane slab;
* reference: the family clip under the preparation time-warp, with the row's
  right-arm adapter blended in around contact; HOLD pose between balls;
* rally clock: startup HOLD, announcement, strike at clip frame 60, recovery,
  next ball from +0.5 s on;
* observation: the deployed 110-D ``hitter_pure`` frame (mocap base pose and the
  announced racket target with their noise models).

Reward and termination follow the paper: BeyondMimic tracking of the reference
(Table A.2) plus the interface's own task reward, here the racket strike terms.
Everything the policy can influence is a differentiable function of the state;
everything else (references, clocks, ball commands) is logged on the tape.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import torch

from .. import a3
from .dynamics import NJ, represent
from .fk import Kinematics
from .rotations import quat_conj, quat_exp, quat_from_yaw, quat_mul, quat_to_matrix, yaw_quat
from .stroke_window import projected_range_excess
from .tracking import TRACK_WEIGHTS, soft_termination, termination_error, tracking_terms

WBT = Path(__file__).resolve().parents[3] / "whole_body_tracking"
FAMILIES = ("stand_forehand", "stand_backhand", "step_forehand", "step_backhand")
RIGHT_ARM = (13, 18, 22, 24, 26, 28, 30)  # shoulder pitch/roll/yaw, elbow, wrist roll/pitch/yaw
LEFT_ARM = tuple(a3.JOINTS.index(a3.JOINTS[i].replace("right_", "left_")) for i in RIGHT_ARM)
HEAD = (11, 16)
TRACKED = ("pelvis_link", "left_hip_roll_Link", "left_knee_Link", "left_ankle_roll_Link", "right_hip_roll_Link",
           "right_knee_Link", "right_ankle_roll_Link", "torso_Link", "left_shoulder_roll_Link", "left_elbow_Link",
           "left_wrist_yaw_Link", "right_shoulder_roll_Link", "right_elbow_Link", "right_wrist_yaw_Link")
STRIKE_FRAME, LAST_FRAME, NEXT_BALL_FRAME = 60, 139, 85


def trace_error(trace, row, gain, tts, floor, t0, step):
    """What the actor is told wrong ``tts`` seconds before the strike (TaskCfg.target_trace): the error (time, y, z) of the
    command in force then, from ``trace`` (strokes, grid, 3; the grid runs from ``t0`` s before the strike down in steps of
    ``step``), frozen from ``floor`` s before the strike on (and after the strike), times ``gain`` per stroke."""
    at = tts.clamp(min=max(floor, 0.0))
    g = torch.round((t0 - at) / step).long().clamp(0, trace.shape[1] - 1)
    return trace[row, g] * gain
IDLE_POS, IDLE_VEL, IDLE_TTS, HOLD_TTS = (0.465, -0.5975, 1.11), (1.925, 0.0, 0.65), 1.2, -1.58
PREP_TTS = 1.0  # the clock shown while a side is prepared (TaskCfg.prepare_probability): no stroke's own (the longest lead is under 1 s)


@dataclass
class TaskCfg:
    assets: str = "assets/wide_stroke_v26_urdf2_plane058_20261110"
    episode_steps: int = 2000  # 40 s
    # preparation leads per family (minimum T, complete L), seconds
    minimum_lead: tuple[float, ...] = (0.50, 0.60, 0.58, 0.64)
    complete_lead: tuple[float, ...] = (0.58, 0.72, 0.86, 0.96)
    # The deploy plane the bank is named after (strike 0.58 m ahead of the station, 8 cm over the table
    # edge) gets most of the questions since 2026-11-19: at the 0.465 m plane every standard Gate3 ball
    # is struck millimetres from the table edge (docs/returns_20261119.md). Until then 0.35 of (0.50, 0.58).
    plane_probability: float = 0.6
    plane_x: tuple[float, float] = (0.555, 0.58)
    # Late announcements. The bank has no backhand or step question announced less than 0.56 s
    # before the strike, while Gate3 commits about 0.5 s ahead (docs/gate3_20261118.md). With this
    # probability per family a drawn question is announced U(short_notice_min_s, T) before its
    # strike instead; the reference then starts inside the preparation warp.
    short_notice_probability: tuple[float, ...] = (0.0, 0.3, 0.3, 0.3)
    short_notice_min_s: float = 0.46
    # Fast balls. Gate3's Planner commits about 0.1 s after the bounce, so a ball that bounces close
    # to the robot or comes in fast is announced 0.23-0.39 s ahead (tools/gate3/make_scenario.py:
    # fast serves 21/36 legal against 72/72 for slow and medium ones). With this probability, in
    # every family, a question is announced U(rush_notice_s) before its strike.
    # Off by default: 9000 iterations with 0.2 (model_51000) lost returns on slow balls in Gate3 and did not
    # gain any on fast ones (docs/ball_paths_20261118.md); 3000 with 0.3 on U(0.30, 0.46) at the 0.58 plane
    # (model_52000) again returned fewer fast balls than the checkpoint it started from (docs/returns_20261119.md).
    rush_probability: float = 0.0
    rush_notice_s: tuple[float, float] = (0.24, 0.46)
    # Supergate questions. Supergate's offline Planner asks for strokes the bank does not have: announced
    # 0.22-0.40 s ahead (bank: 0.50 s at least), flat and slower (racket 0.8-2.4 m/s within -16..+25 deg of
    # level; bank 1.7-3.2 m/s climbing 18-46 deg), up to 1.42 m high, for balls of 1.8-5.1 m/s that are mostly
    # still rising. ``extra_bank`` is a file of such questions in the bank's format, made by
    # tools/supergate/build_questions.py from the Planner's own targets for launches that are not in the
    # frozen suites (path relative to this package's root). With ``extra_probability`` a question is drawn
    # from it, with its own notice and side (docs/supergate_20261119.md).
    # Their reference is a direct stroke, not a clip: there is no time for a clip's backswing (announced
    # 0.25 s ahead, a forehand's racket was still going back at the strike: 0.2 m/s forward for 1.5 commanded),
    # and with the torso where the stand clips have it the backhand targets are out of the arm's reach. The
    # file carries a strike pose per row, solved from the HOLD pose with the waist and the right arm; the
    # reference goes from HOLD to it on a cubic over the notice, arriving with the strike velocity, and back
    # to HOLD over ``extra_recovery_s``. Legs and root stay in the HOLD reference.
    extra_bank: str = ""
    extra_probability: float = 0.0
    extra_recovery_s: float = 0.6
    # Direct reference where the pose is clamped at a soft joint limit: True = the joint's reference rate is zero
    # there (added with the landing-window teacher), False = it keeps the unclamped path's rate, as ft48_137000
    # was trained (train_ft48.sh sets it).
    direct_rate_zero_at_limit: bool = True
    # Half of these questions are drawn cell by cell: the stroke as the rows have it (a ball's stroke is where it
    # is), then one of its nine cells of incoming speed (slow < 2.5, medium, fast >= 4.0 m/s at the strike) x
    # strike height (low < 1.0, middle, high >= 1.2 m), each as likely as the others, then a row of the cell.
    # Rows alone follow what the launches give: a slow low ball is 1 row in 130 of the stand forehands and a fast
    # one 1 in 4, whatever the size of the bank (main_urdf_2's stationary_reach_v5_coverage does the same).
    # This share of the direct questions is asked without a pose: the world's question alone (target position,
    # racket velocity along the face normal, announcement time). The reference keeps waist and right arm at HOLD,
    # and from the announcement until ``extra_free_after_s`` after the strike nothing scores the upper body
    # against it (body and trunk kernels over pelvis and legs only; ``direct_arm``, ``direct_action``,
    # ``direct_waist_roll`` off): the stroke is the policy's, judged by the strike terms. Afterwards the HOLD
    # reference counts again. Legs, root and left arm of a step row still follow the step clip. A pose is one
    # answer among many, and ours was wrong where it mattered: on the high crossover backhands it asked for a
    # shoulder the joint cannot reach in the time and for none of the trunk roll that does the job (ft30-ft39).
    extra_free: float = 0.0
    extra_free_after_s: float = 0.25
    extra_balance: float = 0.5
    extra_speed_edges: tuple[float, float] = (2.5, 4.0)
    extra_height_edges: tuple[float, float] = (1.0, 1.2)
    # Step strokes among them (rows of family 2 or 3: ``build_questions.py --step-beyond``, the balls beyond
    # the stand strokes' reach). The Planner cannot announce a rally ball earlier than about 0.42 s (it is
    # 0.40-0.53 s from the net to the strike plane; the step clips' legs start 0.56 s before the strike), so the
    # step has to fit the notice: root, legs and left arm follow the step clip with its last
    # ``extra_step_lead_s`` compressed into the notice (the clips' own preparation warp), waist and right arm
    # go from HOLD to the row's strike pose, solved with the pelvis where the clip has it at the strike.
    extra_step_lead_s: float = 0.56
    # (notice s, most s): a direct step announced earlier than ``notice`` takes its step that much earlier, by at most
    # ``most``: root, legs and left arm run through the clip's preparation in ``notice`` seconds from the announcement,
    # stand in the clip's strike frame (rates zero) for the rest and go on with the clip at the strike; waist and right
    # arm are untouched. (0, 0): off, the step ends at the strike whatever the notice.
    # 2026-12-09, the user after the packetizer lead went 0.35 -> 0.45 on the robot: "迈步有delay". The clips' timing is
    # tied to the strike (the recorded step to the right leaves the floor 0.24 s before it and lands at it), so a
    # command that comes earlier makes the legs wait: Gate3, real-ball scenes, ft172 199000: the foot of that step left
    # the floor 0.21 s after the announcement at lead 0.35 and 0.26 s after it at 0.45, landing 0.02 / 0.05 s before
    # the strike (a quarter after it); the far steps 0.13-0.15 -> 0.15-0.18 s.
    extra_step_early: tuple[float, float] = (0.0, 0.0)
    # The part of the ``jam_clip`` a direct step to the right is fitted into the notice from, in place of
    # ``extra_step_lead_s`` (0: that). 2026-12-10: in the recorded clip root and legs stand still until 0.24 s before
    # the strike (pelvis 0.2 cm, largest leg joint 0.12 rad; the foot is in the air from 0.22 to 0.02 s before it):
    # with 0.56 s fitted into 0.39 s of notice the first 0.22 s after the announcement are that standing, which is the
    # delay seen in Gate3 (foot up 0.19-0.21 s after the command; the far steps' clips lift theirs after 0.13 s).
    jam_step_lead_s: float = 0.0
    # The strike joint velocities of the bank's step rows were solved with the pelvis at rest, and the reference then
    # puts the step clip's pelvis velocity under them. 2026-12-13, tools/strike_lag.py on ft200 205000: with its root at
    # rest the reference's racket has the commanded velocity in every family (speed 0.99-1.00 of it, elevation 0.0 deg);
    # with the clip's root velocity at the strike frame the right-step backhand's (jam clip: pelvis -0.28 m/s sideways,
    # -0.16 m/s down, turning 0.33 rad/s) is 6-10 deg under the command and the far step forehand's (pelvis turning
    # 0.66 rad/s) 11-18% over its speed; the policy makes up for it against its own reference (wrist roll +1.3..+1.7,
    # wrist pitch -1.1, wrist yaw -0.9..-1.4 rad/s). True: when the bank is loaded those rows' joint velocities are
    # re-solved (least travel under ``target_move_follow_weights``, waist and right arm) so that the racket's velocity
    # and its face's turning rate with the pelvis moving as their clip's does at the strike are the bank's at rest.
    # Stand rows and the poses are untouched. Not with ``extra_step_early`` (there the step is done before the strike).
    extra_step_root_velocity: bool = False
    # With this probability a direct question is announced up to this much earlier than the Planner did.
    # The stroke of a ball is decided by where it is, not by how early it is announced (the actor is told
    # neither): before this, direct questions ended at 0.40 s and clip questions began at 0.46 s, and
    # model_74000 stepped for 0% of the balls left of +0.10 m at 0.44 s, 53% at 0.51 s and 100% at 0.60 s.
    extra_notice_stretch: tuple[float, float] = (0.3, 0.30)
    # (probability, lo, hi): with this probability a direct question announced later than U(lo, hi) seconds before
    # its strike is announced then instead. The bank's notice is main's Planner gated at the net: min(0.405 s,
    # net -> strike plane), 0.22-0.30 s for balls faster than 4 m/s. With the packetizer's commit gate ahead of the
    # net (tools/gate3/planner_main81e_commit_gate.patch) the same balls are announced 0.30-0.40 s ahead; the rest
    # of the probability keeps the bank's notice (a ball hit from close to the net cannot be announced earlier).
    extra_notice_floor: tuple[float, float, float] = (0.0, 0.30, 0.40)
    # (probability, lo, hi): with this probability a direct stand question (not a step) is announced U(lo, hi)
    # seconds before its strike, if that is later than its own notice. Main's Planner predicts the bounce of a ball
    # whose spin it does not know as that of a ball without spin; a served ball keeps its speed there, arrives
    # 0.2-0.3 s before the prediction, and the command leaves after the bounce: on the robot (2026-11-21 and
    # 2026-11-23, 705 strokes) 8% had 0.07-0.30 s of notice and landed 20-38% against 73%, the racket 9-23 cm
    # from the target below 0.24 s. The bank ends at 0.22 s (0.04% of its rows below 0.20 s), and ft48 137000
    # with the commit made later in Supergate returns 79 / 68 / 27 / 1% at 0.30 / 0.25 / 0.19 / 0.15 s with the
    # motors at their limit for under 1% of the control steps (tools/real/serves.py).
    extra_notice_late: tuple[float, float, float] = (0.0, 0.12, 0.26)
    # Three terms for these questions only. After 1000 iterations with the reference alone (ft19) the racket was
    # in place (15 -> 6 cm) but neither moving (0.4-1.1 m/s along the commanded 1.4-2.2) nor facing the ball
    # (46-66 deg off on forehands): the paper's tracking kernels are 0.3 m / 0.4 rad wide and averaged over 14
    # bodies, so they hardly see the arm, and the strike kernels for velocity and face are flat that far out.
    # ``direct_arm``: the waist and right-arm joints against the reference, two scales (0.5 and 0.15 rad).
    # ``direct_face``: (1 + cos) / 2 of the face against the commanded normal, a slope at any angle (model_59000
    # met 60% of these forehand targets with the other side of the blade). ``direct_drive``: the share of the
    # commanded speed the racket has along the commanded direction, capped at 1 (as ``racket_drive``).
    direct_arm: float = 2.0
    direct_arm_std: tuple[float, float] = (0.5, 0.15)
    direct_face: float = 1.0
    direct_drive: float = 1.0
    # ``direct_action``: the commanded waist and arm targets against the reference a little ahead of it. The only
    # term with a gradient straight into the action, not through the learned dynamics. With the three terms above
    # alone (ft20) the racket still reached the strike 21-55 deg off after 1000 iterations and every test suite was
    # below model_59000.
    # How far ahead: a PD joint following a moving target lags it by kd / kp (0.035 s at the waist yaw, 0.067-0.075 s
    # at shoulder and elbow, 0.10 s at the wrist pitch and yaw), and the command acts a control step after the frame
    # it answers. ``direct_action_joint_lag`` adds kd / kp per joint to ``direct_action_lead_s``. With a flat 0.04 s
    # (up to ft27) the arm stayed behind its reference in proportion to how fast it had to travel: at the strike
    # each shoulder joint was short by 0.08-0.11 s of its mean speed over the notice (model_78000, 9400 strokes),
    # and on the high backhands 0.15-0.34 m right of the centre line, whose pose is 1.8 rad of shoulder roll from
    # HOLD, the racket arrived 5 cm under a reference that was itself on the target: 65-127 of 170 field balls of
    # that kind returned, getting worse by the checkpoint, against 310-318 of 319 of the lower ones beside them.
    direct_action: float = 1.0
    direct_action_std: float = 0.35
    direct_action_lead_s: float = 0.02
    direct_action_joint_lag: bool = True
    # ... and past it by what gravity takes: a PD joint under a steady load sits load / kp short of its command.
    # The bank carries that offset per strike pose (``strike_load``, build_questions.py: 0.25 rad at the shoulder
    # roll with the arm raised) and for HOLD; the command target moves between the two with the pose. Without it
    # the term asked for the command at the pose itself: the policy split the difference, the trunk pitch stayed
    # 0.12-0.13 rad and the raised shoulder 0.06-0.09 rad short in every checkpoint, and the high backhands
    # 0.15-0.34 m right of the centre line were struck with the blade's upper rim, 5.6-6.0 cm low (162 of 170
    # field balls of that kind returned by model_85000, 81 by ft34's model_90000, 0.4 cm apart).
    direct_action_gravity: bool = True
    # A joint whose strike pose is close to its commanded-position limit goes there ahead of the cubic. Close to
    # the limit a PD joint has little left to pull with (kp times what is left of the command range, less gravity
    # and damping), so the last of the way is slow whatever is commanded: on the high crossover backhands (shoulder
    # roll to -2.20 of -2.48, 1.6 rad from HOLD in 0.4 s) every checkpoint followed the cubic, ran into the limit
    # halfway (command at -2.48 for 80% of these strokes 0.12 s before the strike) and struck at -2.04, the racket
    # 6 cm low. With the command at the limit from the announcement on, the same policy (ft35 model_95000) has the
    # joint at -1.94 halfway and -2.25 at the strike, the racket 3.7 cm low. The time of the right shoulder roll
    # is warped, s -> s + c s (1 - s)^2 (same pose and velocity at the strike, 1 + c times the speed at the
    # start), with c growing from 0 at ``extra_front_margin[0]`` rad from the limit to ``extra_front_load`` at
    # ``extra_front_margin[1]``, when it travels more than 0.4-0.8 rad: 16% of the stand backhands of the bank,
    # 4% of the forehands. Only that joint: elbow and wrist yaw end as close to a limit on most forehands and
    # arrive within 0.02 rad of the cubic. 0 switches it off.
    extra_front_load: float = 1.5
    extra_front_margin: tuple[float, float] = (0.50, 0.25)
    # ... and its command is allowed to jump there: before the strike the smoothness terms (``action_rate``,
    # ``action_accel``) count that joint's action at this share, in proportion to the warp. With the warp alone
    # (ft36, 2000 iterations) the command still took half of the notice to reach the limit, its step growing
    # by 0.07 rad a tick (0.07, 0.15, 0.22, 0.27, 0.29 rad): the second difference of a 1.8 rad jump costs
    # two hundred times what that ramp does, and the joint struck at -2.08 for -2.04 before.
    extra_front_smooth: float = 0.1
    # A stroke announced late is urgent for every joint of it. The Planner commits after the net, so a fast ball
    # (4-5.5 m/s) is announced 0.22-0.30 s ahead, and those are most of what Supergate's suites lose: of the
    # forehands announced under 0.30 s 17 of 119 came back, of the backhands 158 of 260, against 93% and 85% from
    # 0.35 s on (ft42 model_119000, main). Not the ball's speed: the same fast balls announced 0.42 s ahead are
    # struck as well as slow ones (85-94% inside 4 cm, 0.8 m/s, 10 deg; 6-24% at 0.26-0.31 s). At the strike the
    # wrist yaw is 0.21-0.26 rad behind its reference (12-14 deg of face), shoulder pitch 0.12, elbow 0.10, and
    # no arm command was at a limit at any tick: the commands ramp, as the shoulder roll's did (the cubic starts
    # from rest, the smoothness terms price a jump). ``extra_urgent_load`` is the time warp of
    # ``extra_front_load`` for waist and right arm, and the same relief from the smoothness terms, growing from
    # nothing at ``extra_urgent_notice[1]`` seconds of notice to full at ``extra_urgent_notice[0]``. 0 is off.
    extra_urgent_load: float = 1.5
    extra_urgent_notice: tuple[float, float] = (0.30, 0.40)
    # ... and the share of the smoothness terms an urgent stroke's joints keep. The terms count raw actions, and
    # an action unit is 0.075 rad at the wrists, 0.2 at the elbow, 0.375 at the shoulder: a 0.8 rad jump of the
    # wrist yaw is 10.7 units, 25 times the price of the same jump at the shoulder. With the relief at 0.4 (ft46,
    # notice 0.28 s) the policy's command for wrist yaw, elbow and shoulder pitch still followed the reference
    # itself tick for tick, not the reference ahead by the joint's lag that ``direct_action`` asks for (wanted
    # -0.63, -0.93, -1.08 rad in the first three ticks; commanded -0.14, -0.22, -0.34), and the joints arrived
    # 0.1 s late.
    extra_urgent_smooth: float = 0.02
    # With the motors' torque capped (``torque_limit``) the cubic HOLD -> strike reference of an urgent stroke is
    # not something the arm can follow: it asks for its largest acceleration on the first tick (1.5 times what
    # a constant push over the same time needs, more with the warp above), and the pose terms then pay the
    # policy for being where the cubic is at every tick of the approach. This share of them (``direct_arm``,
    # ``direct_action``, ``direct_waist_roll``, and the upper bodies in the tracking means) is dropped, in
    # proportion to the urgency, until ``extra_urgent_free_window_s`` before the strike: how the arm gets to
    # the strike pose in the time it has is left to the strike terms and the torque limit. 0 keeps them.
    # Cruise through the strike. The cubic above arrives at the strike still accelerating and the recovery starts
    # braking in the same instant: the strike sits on a cusp of every joint's speed, while the racket terms ask for
    # the commanded velocity along the contact path during ``strike_window_s`` on both sides of it. The policy rounds
    # the cusp: its joint speed at the strike differs from the reference by -(15..25 ms) x the reference's
    # acceleration there (forced-notice probes of ft66 141000 and ft68 145000: old forehand, new forehand and
    # backhand, R2 0.5-0.74 per joint with one constant per joint). That is the steep swing of the old forehand
    # (waist roll / pitch 0.33 / 0.63 rad/s short) and the flat one of ft68's (shoulder yaw 1-3.5 rad/s short).
    # With ``extra_cruise_s`` (forehand, backhand) > 0 the reference of a direct stroke reaches the strike joint
    # velocity that long before the strike, with no acceleration left, keeps it until that long after the strike
    # (strike pose -+ velocity x time) and only then recovers; approach and recovery are quintics. 0 = the cubic.
    extra_cruise_s: tuple[float, float] = (0.0, 0.0)
    # Share of the cruise time the step strokes get (ft69: the forehand's cruise also went to the step forehand, whose
    # waist roll then spent 127 ticks beyond its stop against 77). 0 = stand strokes only.
    extra_cruise_step: float = 1.0
    # Straight through the strike (2026-11-28). A joint velocity that is held carries the racket along an arc: the
    # velocity of the bank's steep stand backhands (commanded elevation above 20 deg) turns up 1.8 deg per 10 ms, 3.0 deg
    # since the steady-face re-solve (tools/supergate/strike_arc.py), and the policies follow: Gate3, real-session balls,
    # ft48 137000 / ft89 159000 0.9-1.5 deg per 10 ms through the strike, main's model14200best 0.0-0.2. The robot's
    # racket is 13-19 ms ahead of its schedule; on the steep commands it is 6-8 deg steeper and 26-37% faster than
    # commanded and the returns fly long (tools/real/elevation_bins.py), which is what the operator's hit scale chases.
    # A bank with ``strike_ddq`` (tools/supergate/strike_straight.py: the joint acceleration that cancels the arc,
    # J ddq = -d/dt(J) dq) makes the cruise a straight line at a constant speed: inside it the reference is
    # strike pose + dq t + ddq t^2 / 2, and the quintics on both sides meet it in position, velocity and acceleration.
    # Used whenever the cruise is on and the bank has it.
    # ft92 (that reference as first built: the acceleration constant over the whole cruise, plain quintic recovery) looked
    # odd to the user, 2026-11-29: the reference's elbow is still accelerating when the cruise ends and the quintic
    # brakes late, so it carries on 0.79 rad past the strike pose against the cubic's 0.23 (the policy: 0.48 against
    # 0.17, elbow peak 4.4 against 3.1 rad/s). ``extra_cruise_taper``: the acceleration is ddq (1 - (t / tc)^4)^2, full
    # at the strike and zero where the cruise ends (the velocity still turns 2.5% of what a held joint velocity gives
    # within 20 ms of the strike, 12% within 30 ms). ``extra_cruise_brake`` c: the recovery is run on the warped clock
    # s + c s (1 - s)^2, 1 + c times as fast at its start, with the same velocity where it joins the cruise: what the
    # joint travels past that point falls by 1 / (1 + c) (0.109 s x its speed for the plain quintic; the cubic had 0.089).
    extra_cruise_taper: bool = False
    extra_cruise_brake: float = 0.0
    extra_urgent_free: float = 0.0
    extra_urgent_free_window_s: float = 0.06
    # The waist roll joint against the reference during a direct stroke, on its own and at a tight scale. A
    # racket 0.55 m from that axis moves 5.5 cm for 0.1 rad of it, and the swinging arm's reaction turns the trunk
    # the other way: the reference asked for -0.06 rad on the high crossover backhands, the joint stayed at +0.01
    # (3.8 of the 5.4 cm the racket was low, ft37 model_99000), the command at its limit for a few ticks only.
    # ``direct_arm`` averages ten joints at 0.15 rad and hardly sees it; the strike terms see it for 0.12 s around
    # the strike, after the command that would have mattered. Bank ``..._roll.npz`` asks for -0.09..-0.23 rad there.
    direct_waist_roll: float = 1.0
    direct_waist_roll_std: float = 0.05
    # The left arm at its reference and at the reference's speed, outside the stroke itself (from
    # ``left_arm_after_s`` after the strike to ``left_arm_before_s`` before the next one, and in every hold).
    # Nothing held its joints: the body terms see where the hand is, which the wrist hardly moves, and a slow
    # drift costs no action rate. With the hand's mass randomized (0.25-1.25 kg) the policy took to trimming
    # with it: over the second after a strike the left wrist bent 30-37 deg and the elbow 10 deg and came back
    # (model_68000, model_74000; 3-6 deg before the randomization), seen on the robot as corrections after the
    # hit. During the stroke the arm stays free to counter the swing (it moves 10-20 deg there, as before).
    # Kernels over the seven joints' rms error (rad) and rms speed error (rad/s).
    # The feet at the reference's own speed (zero in HOLD and in the stand strokes, the clip's in a step), from
    # ``feet_slip_after_stand_s`` after an entry from the official stand (0.265 m between the feet; the policy's
    # stance is 0.45 m, and it slides them out in the second after the 3 s handoff). The position terms let a
    # planted foot creep: on main's stack model_85000 kept sliding the right foot by a centimetre about once a
    # second while it stood (43 cm of path in 17 s for 2.6 cm net; model_59000 17 cm, all of it the stance
    # change), and did the last 2 cm forward of its stance change during the first stroke instead of at the entry.
    # 4 s: the 3 s handoff and the second the stance change takes. With 6 s the first ball of most training
    # episodes (announced 4-6 s after the stand) fell outside the term, and model_91000 still moved its feet
    # 2.6-4.4 cm forward during the first stroke in Gate3.
    feet_slip: float = 1.0
    feet_slip_std: float = 0.08
    feet_slip_after_stand_s: float = 4.0
    # In a hold the two hip-roll commands sit on the joints. How hard the legs press sideways against the floor
    # is a direction no other term sees: the stance stands either way while friction holds. model_59000 held
    # its hip rolls 2-6 mrad from their commands and its feet did not move; model_74000 to model_87000 commanded
    # them 24-30 mrad inwards, and in Gate3's entry replayed (tools/entry_replica.py contact=gate3) the stance
    # crept from 0.45 to 0.41 m in 17 s; on main's stack the right foot slid about a centimetre every second
    # and the weight swung between the feet at 1.5 Hz (the feet "trembling" and the sway in the holds).
    stance_command: float = 1.0
    stance_command_std: float = 0.012
    # The trunk at rest between strokes: the three waist joints at the reference's pose and speed outside the
    # stroke (from ``waist_rest_after_s`` after a strike, when a direct stroke's recovery is over, to
    # ``left_arm_before_s`` before the next). A backhand turns the trunk 35-45 deg and leans it 6-10 deg; in
    # Gate3's holds the waist roll of model_91000 was still moving at 8 deg/s over a 6.7 deg range (model_59000:
    # 3 deg/s, 2.3 deg), seen as the upper body swaying all the time.
    waist_rest: float = 1.0
    waist_rest_std: float = 0.05
    waist_rest_speed_std: float = 0.15
    waist_rest_after_s: float = 0.7
    # The body at rest between strokes (2026-11-30). On the robot both ft48 137000 and ft89 159000 rocked forwards and
    # backwards while they waited (pelvis 2 cm peak to peak at 0.85 Hz: 5 cm/s and 3 deg/s), and the simulator does the
    # same once the mocap pose is late (``mocap_delay_ticks``). Nothing in the reward minds: ft89 159000 holding with
    # the pose four ticks late rocks 82% of the time and collects 11.984 per second, 11.981 when it stands still
    # (tools/hold_rock.py) - the tracking kernels on the root's velocity are 1 m/s and 3.14 rad/s wide. This term is
    # that velocity term with the width of the rocking: at rest (the same times as ``waist_rest``) the pelvis' horizontal
    # velocity and its roll / pitch rate against the reference's (zero in a hold). 0 = off.
    # ``hold_still_hold_only``: the term counts only in the hold itself (startup and after a clip's last frame, 1.2 s or
    # more after a strike). ft104 had it at every "rest" time, i.e. from 0.7 s after each strike, and learned to stop
    # sooner after a stroke (share of the term collected 0.7-0.9 s after a step strike 0.12 -> 0.33, 0.9-1.2 s
    # 0.46 -> 0.87; tools/term_by_phase.py) by swinging the trunk less: waist pitch at the strike of a far step backhand
    # 8.6 -> 6.0 deg, racket 2 cm shorter, far backhand in Supergate 424 -> 337 of 598, Gate3 step scene 95 -> 85.
    # False reproduces ft104.
    hold_still: float = 0.0
    hold_still_speed_std: float = 0.04  # m/s
    hold_still_rate_std: float = 0.06  # rad/s
    hold_still_hold_only: bool = True
    # Heading in the hold (2026-11-30). In both simulators the feet turn on the floor during strokes: over a run of backhands
    # the whole stance creeps to the left and settles (Gate3 real scenes: pelvis yaw +5..+8 deg with the feet turned as much;
    # on the robot 0 +- 3 deg in six sessions, feet where they were), and forehand returns fall with that heading (ft106
    # 165000, Supergate general: 82% legal under +7 deg, 49% at 9-13). No policy turns back at any speed in the hold (ft89:
    # +6.5 -> +3.6 deg in 30 s), and the ones trained with the stillness term in the hold only do it at half that (ft106
    # 165000, ft108 162000 settle at +7..+8 deg; forehand 222 and 269 of 349 against ft89's 296). > 0: a third part of the
    # term, a kernel of that width (rad) on the pelvis orientation against the reference's: still AND facing the table.
    hold_still_heading_std: float = 0.0
    # The settled hold only (2026-11-30). Counted from the hold's first tick (1.58 s after a strike) the term still shortened
    # the far strokes: Supergate far suite on fit6, ft102 165000 -> ft110 at +1000 / +3000 iterations: 84.0 -> 81.7 -> 76.9
    # (ft102's own last checkpoints 82.2 / 83.1 / 84.0), racket short of the far backhand command by 3.7 -> 5.1 -> 5.6 cm, peak
    # torque share 0.69 -> 0.55, the step 0.3 cm shorter; ft89 line -1.1 cm (ft108). The share of the term in a hold's first
    # 0.2 s rose 0.82 -> 0.93: the policy arrives stiller by lunging less. The rocking on the robot is a matter of the steady
    # hold (it went on for 90 s). > 0: the term counts only once the hold is this old (s).
    hold_still_after_s: float = 0.0
    # Hold upright (2026-12-14; 0 = off). In the hold the pelvis' roll and pitch against the reference's, at a kernel of
    # ``hold_upright_std`` rad. Why: the stance yields to a steady load - under 8 N on the chest ft200 205000 settles
    # 1.3 deg along the force, the robot under a true vertical stands 2.3-2.8 deg back on its heels and creeps there in a
    # long wait on the mocap too (logs of 2026-12-14) - and nothing prices it: ``trunk_upright``'s kernel is 0.12 rad
    # (1.3 deg costs 3.5% of a weight of 0.5), the paper's root kernel 0.4 rad. Counts from ``hold_upright_after_s`` into
    # the hold (the return from a stroke is not a stance fault).
    hold_upright: float = 0.0
    hold_upright_std: float = 0.02
    hold_upright_after_s: float = 0.5
    # The trunk in the hold (2026-12-07). On the robot ft166 196000 (and ft158 221000) sway where ft128 163000 does not: in the
    # long holds the trunk (IMU) rolls 0.33 deg rms at 1 Hz against 0.04 and pitches 0.24 deg against 0.06 below 0.75 Hz, with
    # the pelvis as still as ft128's (0.06 / 0.04 deg); the waist commands move 3-8 times more (tools/hold_dither.py, scratch
    # probe/dither_spectrum.py; the Gate3 pause scene on the robot-like plant gives the same order ft128 < ft160 < ft165 <
    # ft166). Nothing in the reward sees it: ``hold_still`` reads the pelvis only, and ``waist_rest``'s speed kernel is
    # 0.15 rad/s wide (the sway is 0.04 rad/s) and cannot be narrowed, because it also counts during the recovery (ft104).
    # This term is ``hold_still``'s rate kernel for the three waist joints, in the hold only and as a penalty (zero with the
    # waist at rest, so the other terms keep their scale; ``arm_rest``'s form). 0 = off.
    # FAILED as ft167 (ft166 + this term, 2026-12-07): the sway did not fall. The waist's rates are an effect: the commands
    # of the whole balance loop move in the hold after a stroke (``hold_action_slow``). Leave it off.
    trunk_still: float = 0.0
    trunk_still_rate_std: float = 0.06  # rad/s, root of the summed squares of the three waist joint rates
    trunk_still_after_s: float = 0.0
    # One-sided episodes (2026-11-30). Every question draws its family afresh, so an episode is half forehand, half
    # backhand; the test suites and the robot's sessions are 70-90% backhand, and there (Gate3, Supergate) the stance creeps
    # to the left over a run of backhands and settles 3-9 deg off, a different heading for every checkpoint, with the
    # forehand (MJCF) or the short-notice backhand (fit6) paying for it. In training the pelvis yaw at the strike is +0.3 deg
    # at every floor friction (tools/heading_creep.py): the policy has never met the turned stance, nor a reason to
    # turn back. With this probability an episode keeps one side for all its questions (``side_run_backhand`` = the
    # share of those that are backhand); a bank row of the other side falls back to a clip question of the kept side.
    # The outgoing ball counts only where the racket meets the ball (2026-11-30). ``return_velocity`` and ``landing`` score
    # the racket's velocity and face on every tick of the strike window as if the ball were struck there, wherever the
    # racket is ("both balls leave from the commanded strike point"): a stroke that is nowhere near the ball collects them
    # all the same. On the robot (11-30, 112 strokes) 29 were swung past the ball and 44 touched without landing; with the
    # Planner's prediction within 30 ms / 5 cm 1 stroke in 40 missed, outside it 28 in 65 - and every run so far was
    # trained with ``target_error`` 0, i.e. told the exact strike. > 0: the two terms are multiplied by a kernel of this
    # width (m) on the racket's distance from the TRUE strike point at the tick; used with ``target_error`` > 0, so that
    # what the actor is told is off as on the robot and only a stroke that is at the ball earns the outgoing ball.
    landing_reach_std: float = 0.0
    side_run_probability: float = 0.0
    side_run_backhand: float = 0.7
    left_arm: float = 1.0
    left_arm_std: float = 0.2
    left_arm_speed_std: float = 0.4
    left_arm_after_s: float = 0.3
    left_arm_before_s: float = 0.5
    # Both arms in the hold (2026-12-03). The user: after every stroke the left and right hands drift instead of holding
    # the HOLD pose, the right hand ends up high. Measured in Gate3 on the real balls of 12-02 (tools/gate3/hold_pose.py):
    # in the hold the racket point sits 8 cm (ft128), 13-16 cm (ft139, ft140) above its place before the first ball and
    # keeps rising for seconds (ft140: +7 cm 0.3-0.6 s into the hold, +20 cm after 2-4 s; right shoulder pitch -0.02 ->
    # -0.14 rad from HOLD), the left wrist pitch is 0.12-0.18 rad off 64-97% of the time, ft48 137000 has the right wrist
    # pitch +0.3 rad, and the pose after a stroke is not the pose before the first ball; the offsets are in the policy's
    # targets, not tracking errors. Nothing holds an arm there: the waist has ``waist_rest`` (0.05 rad wide; it is within
    # 0.04 rad of HOLD), the left arm ``left_arm`` (0.2 rad wide), the right arm only the tracking kernels. This term is
    # ``waist_rest`` for the fourteen arm joints, in the hold only (as ``hold_still_hold_only``: a rest term that starts
    # 0.7 s after the strike shortened the strokes, ft104) and as a penalty (zero with both arms at HOLD and at rest, so
    # the other terms keep their scale; ``step_reach``'s form). 0 = off.
    arm_rest: float = 0.0
    arm_rest_std: float = 0.05  # rad, root mean square over the arm joints
    arm_rest_speed_std: float = 0.15  # rad/s
    # 2026-12-03, ft142: the narrow kernel alone pulls nothing from far away. The hold after a stroke came to HOLD (every arm
    # joint within 0.08 rad; it started 0.1-0.15 rad off), the pose before the first ball did not (right shoulder yaw -0.29,
    # wrist roll -0.26, wrist yaw +0.41 rad in the training simulator, tools/hold_probe.py; the same pose in Gate3): 0.3 rad
    # off, exp(-err / 0.05^2) is flat. A second, wide kernel shares the pose half of the term (0 = off, ft142 as trained).
    arm_rest_wide_std: float = 0.0  # rad, root mean square over the arm joints
    # The settled hold only (2026-12-04), as ``hold_still_after_s``. On the ft141 line the term cost nothing (far suite 932 ->
    # 933 -> 929), on ft134 it did: ft145 (ft134 171000 + arm_rest + wide + idle_pos) far suite 942 -> 911 after 1000
    # iterations, 899 after 4000 (ft134's recipe unchanged, today's code, 1000 iterations: 936), 45 balls lost and 2 won
    # in pairs, the racket 1 cm further short of the far commands (backhand step y -7.5 vs -6.5 cm), peak torque share of
    # the far backhand 0.60 -> 0.55; at 0.4 x the learning rate the same (ft147: 892). > 0: the term counts only once the
    # hold is this old (s), so arriving in the hold with the arms still moving costs nothing.
    # RESULT: not usable on the ft134 line. With 0.5 s free the far suite is back at the control's (ft150 929, ft151 925
    # vs 929), but the arms then settle OFF the hold pose (Gate3: both wrist pitches -0.2 rad, right wrist yaw +-0.2 rad,
    # beyond 0.10 rad 67-100% of the hold; ft134 without the term: one joint, 39%), with the narrow kernel at 0.05 (ft150)
    # and at 0.10 (ft151) alike. Left for the record; the adopted recipe (ft144) has it at 0.
    arm_rest_after_s: float = 0.0
    # The end of the stroke as well (2026-12-12, ft199 = ft197's recipe with the side split at -0.46): from 1.05 s after the
    # strike - every clip is back at HOLD 0.90 s after it (frame 105) and stays there to its last frame (1.58 s) - the
    # right arm of some strokes swings on past HOLD and comes back a second later (Gate3 209000: shoulder pitch +0.5 rad
    # against HOLD's -0.35, wrist yaw -0.8, the racket down to 0.93 m, 31 self-contact events in 11 scenes; the training
    # simulator shows it too, tools/return_dip.py: wrist yaw 0.46 rad or more below HOLD in a tenth of the stand
    # backhands, 0.09 with ft197; it starts in the stand forehand at 205000). The term counts in the hold only, so
    # nothing but the tracking kernels holds the arms there. > 0: it also counts in the stroke once the strike is this
    # long past (s; the reference is HOLD at rest from 0.90). Not the 0.7 s of ft104's rest term, which shortened the
    # strokes: there the reference is still on its way back.
    arm_rest_return_s: float = 0.0
    # Early preparation (2026-12-12, user: "为什么不能提前引拍"). The Planner knows the SIDE of a ball long before it knows
    # the strike point well enough to command it (first command 0.39 s before the strike, the ball seen 0.76 s before
    # it; the place predicted 0.60 s ahead is 9 cm off, median), and the balls commanded less than 0.30 s ahead are the
    # ones lost (ft166 196000, exact commands: 62% legal under 0.25 s, 87% at 0.25-0.30 s, 95% from 0.34 s; if they
    # were as good as the rest: +47 of 1200 general, +14-22 of 726 human balls). With this probability a direct
    # stroke is preceded by a prepare phase of ``prepare_s`` seconds in which the actor is told the side only - the
    # side's median target and velocity with the clock standing at PREP_TTS - and the reference takes waist and right
    # arm from HOLD to that side's ready pose over ``prepare_blend_s`` (smoothstep); root, legs and left arm stay
    # HOLD. The ready pose is ``prepare_pose`` = (share, s): that share of the side's median strike offset, held back
    # by its median strike rates times s - a point every stroke of the side passes near, with room to run up. The
    # stroke then starts from it: the offset fades as the strike pose comes in. ``prepare_wrong``: share of the
    # prepares that show the other side (the split is a prediction too). ``prepare_false``: share of them that no
    # stroke follows (the reference goes back to HOLD). Half of the strokes should stay unprepared: the deployed
    # Planner does not send the packet until it is patched.
    prepare_probability: float = 0.0
    prepare_s: tuple[float, float] = (0.10, 0.40)
    prepare_blend_s: float = 0.25
    prepare_pose: tuple[float, float] = (0.5, 0.04)
    prepare_wrong: float = 0.1
    prepare_false: float = 0.1
    # The target of the idle packet (what the actor is told before the first ball), relative to the station. The Runner
    # takes it from the bundle: the strike plane and the middle of the forehand box (pp_policy.hpp, "pre-engage hold
    # target"), so the bundle options move it: --strike-plane 0.58 with --lateral-reach -0.92 and --side-split -0.46
    # give (0.58, -0.69, 1.11), with the split at -0.34 (0.58, -0.63, 1.11). The default is the box centre of the
    # first tasks (plane 0.465): trained with it and deployed with another, the policy stands before the first ball
    # in a pose of its own (Gate3, 2026-12-03: right elbow +0.3 rad, wrist roll -0.3; the racket 7-10 cm below its
    # place after a stroke) whatever the startup hold was trained to do.
    idle_pos: tuple[float, float, float] = IDLE_POS
    # The keep-out edge of these questions. Supergate's protocol HOME is 0.50 m behind the table edge (strike
    # plane 8 cm over the table); we run it, like everything else since 2026-11-19, with the robot 0.58 m
    # behind the edge (``SUPERGATE_HOME_X=-0.58``), so it is the same edge as ``table_edge_x``.
    extra_table_edge_x: float = 0.58
    # Low balls. Gate3's fixed-HOME serves all arrive 0.82-0.84 m high, below the first percentile
    # of the bank's backhand questions (median 1.03 m). With this probability a question is drawn
    # from the family's rows no higher than ``low_z_max`` (the deploy-plane slab otherwise).
    low_probability: float = 0.25
    low_z_max: float = 0.88
    # ... and this share of them is moved onto the deploy plane (``plane_x``): the bank has no question
    # below 0.98 m there, and Gate3's short low balls at the 0.58 m plane were returned 27 times of 72.
    low_on_plane: float = 0.5
    # The same for the other questions: this share of those not drawn from the plane pool is moved onto
    # the deploy plane. With the station 0.58 m behind the table edge the strike is on the edge (x = 0)
    # and Gate3's standard ball arrives there 0.90-0.92 m high; the plane pool starts at 0.98 m.
    plane_shift: float = 0.5
    # High balls: 8% of the bank's questions are above 1.12 m and they are the weakest height in
    # the simulator (0.95-0.97 against 0.98-0.99). Drawn like the low balls.
    # (0.12 raised that to 0.99 in the simulator, but only in the run that also had the fast balls; off by default.)
    high_probability: float = 0.0
    high_z_min: float = 1.12
    # Wider ball paths: each question's target is moved by U(+-jitter) per axis, so the policy
    # also meets targets between and slightly outside the bank rows (the family boundaries are
    # thin in the bank and Gate3 serves land on them). The teacher's arm adapter is not re-solved.
    target_jitter_pos: float = 0.02
    target_jitter_vel: float = 0.10
    # Side boundaries. Gate3 serves a ball 0.26 m to the right of the station, which the Planner gives
    # to the backhand: the very edge of the backhand questions (first percentile -0.27 m), and with the
    # pelvis still off to the left from the previous step it is 0.30-0.35 m from the robot. Those returns
    # left the table sideways (11 of the 14 lost returns in two 100-ball runs, azimuth off by 12-24 deg).
    # With this probability a question comes from the outer tenth of its family's lateral range and is
    # moved up to ``edge_overreach`` further out, across the boundary to the neighbouring stroke.
    # (0.15 with questions pushed across the boundary did not work; with ``side_consistent`` below it does.)
    edge_probability: float = 0.15
    edge_overreach: float = 0.06
    # Only the forehand/backhand split: stand-forehand questions pushed left across it and stand-backhand
    # ones pushed right (the Planner switches sides at -0.25 m with a 0.04 m hysteresis, so either stroke
    # can be asked for a ball up to 6.5 cm on the other side of the policy's own -0.275 m boundary).
    edge_split_only: bool = True
    # Keep jittered and edge questions inside their own stroke's lateral range (2 mm short of each
    # boundary between neighbouring strokes): step forehand | -0.58 | stand forehand | -0.275 | stand
    # backhand | 0.10 | step backhand. Without it a +-2 cm jitter labelled the same position with both
    # strokes near every boundary, which is where the returns left the table sideways.
    side_consistent: bool = True
    side_bounds: tuple[float, ...] = (-0.58, -0.275, 0.10)
    # Balls at the hitting shoulder (2026-12-02; tools/supergate/jam_step.py, jam_bank.py). High targets 0.22-0.34 m
    # right of the centre line are the stand backhand's hole: >= 1.25 m 40% legal with the racket 7 cm low at any
    # notice (ft128 163000), where the same policy returns 98% of the targets 12 cm further left and 8 cm higher. Bank
    # rows flagged ``step_cross`` are direct backhands struck from the OTHER side's step clip: root, legs and left arm
    # of the step forehand (pelvis 12 cm to the right at the strike), waist and right arm a backhand solved at that
    # pelvis. ``jam_bounds`` (right, left edge, m in station axes) is the lateral range asked that way: stand
    # backhands, clip questions too, are then asked left of it only. Empty: off.
    jam_bounds: tuple[float, ...] = ()
    # The feet's place in the world on a wide kernel (2026-12-02, ft134): the cross-step rows asked the right foot
    # 20 cm to the right (6 cm lift) and after 8000 iterations no foot had left the ground (pelvis 2-5 cm of the 12).
    # ``feet_pos`` (6 cm), ``feet_station`` (5 cm) and ``root_xy`` (4 cm) are flat that far out (0.06 / 0.00 / 0.04 of
    # their full value against 0.83 / 0.39 / 0.37 in the step forehand): nothing pulls a foot that has not stepped,
    # and the racket reaches these balls without a step. The far steps never needed it: their balls are out of reach
    # from the stand. A penalty that is zero with the feet in place: ``step_reach * (exp(-err / std^2) - 1)``, err the
    # two feet's mean squared horizontal distance from the reference's. 0: off.
    step_reach: float = 0.0
    step_reach_std: float = 0.15
    # False: the term counts while the reference moves only, not in its hold (2026-12-07). Tried as the cause of the
    # trunk motion that came with the jam line (Gate3 pause scene, robot-like plant, 0.25-0.75 Hz in the hold: ankle-pitch
    # command 0.38 deg rms for ft128, 0.83 for ft134 without the term, 2.16 for ft135 = ft134 + the term) and REFUTED:
    # ft168 (ft165 + this switch off, 3000 iterations) kept 1.98-2.48 with the trunk roll higher (0.43-0.47 against 0.28).
    # ft135 moved because it really steps; the motion sits in the holds after a step to the right and, on the robot, in
    # every hold after a stroke (``hold_action_slow``). The switch stays for the record; leave it on.
    step_reach_in_hold: bool = True
    # The clip the ``step_cross`` rows take root, legs and left arm from, in place of the other side's step clip
    # (2026-12-03): the user's recording of a backhand from a step to the right, through tools/supergate/jam_clip.py
    # (140 frames, strike on frame 60, HOLD at both ends). Its foot leaves the ground 0.24 s before the strike and
    # lands at it; the step forehand clip's does 0.46 .. 0.18 s before, which a question with 0.3-0.4 s of notice
    # meets already under way. The bank's poses must be solved at THIS clip's strike pelvis (jam_bank.py --clip).
    # A path, absolute or from the package root. Empty: the other side's step clip.
    jam_clip: str = ""
    # The far step backhand with the pelvis turned towards the ball (2026-12-04, the user: "回球率 还不够"). With the
    # trunk lean bounded to what the waist-pitch motor holds (tools/supergate/trunk_hold.py) 27% of the far step
    # backhand's targets have no strike pose from the step backhand clip's pelvis (72% of those 0.59 m or more left);
    # the pelvis turned 10 / 20 deg further towards the ball gives 92 / 98% of them one, with LESS waist-yaw travel
    # (the slowest joint of these strokes). The file (tools/supergate/step_scale.py --turn --levels) holds L copies of
    # the step backhand clip, level i with i / L of the added turn and the leg joints solved for the same feet. A
    # bank row's ``step_far`` weight in [0, 1] (trunk_hold.py --far-clip: by how far left its target is; the row's
    # pose is solved at the blended strike pelvis) places its root and legs between neighbouring levels (level 0 =
    # the step backhand clip itself). A path, absolute or from the package root. Empty: off.
    far_clip: str = ""
    # rally clock
    immediate_probability: float = 0.35
    next_ball_steps: tuple[int, int] = (0, 80)
    dwell_probability: float = 0.5
    dwell_steps: tuple[int, int] = (125, 275)
    # resets
    stand_probability: float = 0.25
    stand_hold_steps: tuple[int, int] = (200, 300)
    long_hold_probability: float = 0.15
    long_hold_steps: tuple[int, int] = (500, 1000)
    stand_x: tuple[float, float] = (0.03, 0.10)
    stand_yaw: float = 0.3
    # Entry stance. Gate3 enters from the 0.265 m official stand and the feet were found stuck at
    # 0.35 m, a width between the stand and the 0.47 m HOLD reference that a default-stand start
    # never shows. With this probability a stand start begins at a random blend of the two poses.
    stance_blend_probability: float = 0.5
    # Entry handoff. On entering MOTION the Runner cross-fades the official stand controller into
    # the policy over 3 s (PpCommandTransition::BeginImpedance, smootherstep on the two PD torque
    # laws). Without it a stand start hands the policy full authority at once and it learned to
    # throw the feet apart in half a second; under the handoff that became a slow push the floor
    # resisted, and Gate3 was left 0.33 m wide with the trunk rolled 3.5 deg until the first ball.
    # With this probability a stand start runs the handoff (docs/entry_20261118.md).
    entry_handoff_s: float = 3.0
    entry_handoff_probability: float = 0.8
    midstroke_probability: float = 0.5  # reference-state starts placed inside the stroke
    rsi_xy: float = 0.03
    rsi_yaw: float = 0.1
    rsi_joint: float = 0.03
    rsi_lift: float = 0.005
    # Random pushes: at this rate per second an environment's root velocity is kicked by up to these
    # amounts (m/s in x/y and z, rad/s about the vertical). The kick is not something the learned
    # dynamics can predict, so the replay treats it as a window boundary (core/trainer.py).
    push_rate: float = 0.12
    push_xy: float = 0.4
    push_z: float = 0.1
    push_yaw: float = 0.3
    # Push forces (training only unless the trainer's ``push_eval``; 0 = none, the recipes before 2026-12-14). The
    # kick above is ONE tick: the whole robot, feet included, gets a velocity, and nothing has to be leaned against.
    # A hand on the chest is a force that lasts, acts above the centre of mass and bends the trunk over the waist
    # (the user, 2026-12-14: "我发现我如果往机器人的胸前推 他还是会倒 可能是这个原因 我们的随机推没加好";
    # tools/push_probe.py: ft200 205000 falls in 20% of the robots under 40 N for 3 s on the sternum). While the
    # reference is in a hold (not during the entry handoff) a push starts at ``push_force_rate`` per second: a
    # horizontal force of ``push_force`` N (uniform) in any direction on the torso, ``push_force_above`` m over its
    # centre of mass (uniform; waist to shoulders), for ``push_force_s`` seconds (log-uniform), with ramps of
    # ``push_force_ramp_s`` at both ends; it ends with the hold (over one ramp). The actor is not told; the dynamics
    # model is (five more inputs: the force and its moment in the root frame, core/dynamics.py), so the policy
    # gradient sees what the force does. A resume from a checkpoint without it needs ``wm_refit_iterations``.
    push_force_rate: float = 0.0
    push_force: tuple[float, float] = (10.0, 70.0)
    push_force_s: tuple[float, float] = (0.1, 3.0)
    push_force_above: tuple[float, float] = (-0.15, 0.25)
    push_force_ramp_s: float = 0.1
    # Long pushes are small ones: a push longer than ``push_force_long[0]`` s draws its force from ``push_force[0]`` to
    # ``push_force_long[1]`` N. Why (tools/push_probe.py, 2026-12-14): ft200 205000 stands 40 N for 1 s and falls in
    # 28% / 100% of the robots under 15 / 25 N held for 20 s, and under 4-8 N it settles 0.8-1.3 deg along the force:
    # a stance that yields to a steady load, which is what a robot whose balance is not the model's shows in a wait
    # (Gate3 with the torso's centre of mass 3 cm back, 5 Nm = 4 N on the chest: -2.4 deg). (1e9, 0) = no such rule.
    push_force_long: tuple[float, float] = (1.0e9, 0.0)
    # Stance turns (training only): at this rate per second an environment whose reference is in the hold AFTER a
    # stroke starts a slow turn of the whole robot about the vertical through its pelvis: by up to +-``stance_turn``
    # rad (uniform), never to a heading beyond +-``stance_turn_limit`` rad, at ``stance_turn_speed`` rad/s; the turn
    # ends with the hold. Like the pushes, the dynamics model cannot predict it: every tick of a turn is a window
    # boundary of the replay (core/trainer.py). Why (2026-12-11, the user saw both hands rise over the head in a wait
    # after a stroke): in Gate3 the feet turn on the floor over a run of strokes; a hold after a stroke (the actor still
    # reads that stroke's target) with the stance turned 8 deg and more raises both arms, leans the pelvis back and
    # turns on by itself (tools/hold_turn.py: ft190 202000 shoulder-pitch targets -0.69 / -0.75 against -0.45 / -0.55
    # of the paired controls, ft172 199000 -0.60 / -0.67). Training almost never meets that state: 0.26% of the
    # after-stroke hold time lies beyond 8 deg (tools/hold_turn.py mix=train). 0 = off.
    stance_turn_rate: float = 0.0
    stance_turn: float = 0.2
    stance_turn_limit: float = 0.3
    stance_turn_speed: float = 0.1
    # With ``stance_turn_reset`` the episode ends (as a time-out does) when a hold that was turned ends: no stroke is
    # played from a turned stance, so the option changes what the policy meets in the hold and nothing in the strokes.
    # (ft191, without it: the arms stay down in the turned hold, but strokes asking for the torque limit 13.8 -> 16.8%
    # of the general suite, short-notice ones 37.7 -> 52.7%.)
    stance_turn_reset: bool = False
    # With ``stance_turn_return`` a turn is undone inside the same hold: the robot is turned out, and turned back at the
    # same speed in time for the next ball (the task knows when it comes), staying turned ``stance_turn_stay_s`` at
    # least; the size of a turn is cut to what the rest of the hold leaves room for. No stroke starts from a turned
    # stance and no episode is cut short. (ft192, with the reset instead: limit strokes 15.2% against ft190's 13.8%.)
    stance_turn_return: bool = False
    stance_turn_stay_s: float = 0.5
    # sensing (uniform half-widths / gaussian std), HOPE recipe
    joint_offset: float = 0.01  # per-env encoder offset: shifts observation and action zero
    noise_gyro: float = 0.2
    noise_joint_pos: float = 0.01
    noise_joint_vel: float = 0.5
    # Quiet worlds. The noise above moves every model's commands in the hold by about 0.5 deg (0.25-0.75 Hz), so a policy
    # whose commands move by themselves is not told apart from one that only answers the noise: without sensor noise
    # ft128's commands in the hold after a stroke move 0.19 deg rms (right shoulder pitch) / 0.17 (hip pitch) / 0.25 (ankle
    # pitch), ft166's 0.52 / 0.43 / 0.50 - with it 0.52 / 0.52 / 1.9 against 0.44 / 0.58 / 1.7 (tools/hold_probe.py
    # dwell=20 cmd=1 smooth=0.2 noise=0|1). The robot is the quiet case (2026-12-06: ft128 0.08 deg, ft166 0.42).
    # ``quiet_probability``: share of the episodes whose sensor noise (gyro, joints, mocap, target) is scaled by a draw
    # from [0, ``quiet_noise``]; the others keep it whole. ``hold_action_slow`` counts in the quiet worlds only.
    quiet_probability: float = 0.0
    quiet_noise: float = 0.1
    mocap_bias: tuple[float, ...] = (0.005, 0.005, 0.003)
    mocap_noise: tuple[float, ...] = (0.003, 0.003, 0.005)
    mocap_rpy_bias: tuple[float, ...] = (0.005236, 0.005236, 0.008727)
    mocap_rpy_noise: tuple[float, ...] = (0.003491, 0.003491, 0.005236)
    # Mocap dropouts. On the robot the motion-capture link occasionally drops, for up to about a second.
    # The Runner then holds the last base pose it applied (position and attitude: in the 110-D contract both
    # come from mocap), so gravity, heading, base position and the target relative to the base all freeze in
    # the observation while gyro, joints and the strike clock stay live. On main (81e606a0c,
    # pp_planner_input.hpp: kBasePoseHoldAfterS 0.02, kBasePoseRescueAfterS 0.5; PpBasePoseHold) the hold
    # lasts until the sample is 0.5 s old, then the Runner leaves MOTION for the PD stand
    # (pp_runner_control.hpp, ObserveMocap) and MOTION is entered again through the entry handoff; the Runner
    # our Gate3 binaries were built from (7990f18c2) held for 1.0 s. The range covers both.
    # At this rate per second an environment's mocap pose freezes for U(mocap_dropout_s).
    mocap_dropout_rate: float = 0.05
    mocap_dropout_s: tuple[float, float] = (0.06, 1.0)
    # Mocap latency (2026-11-30). The base pose the Runner gives the policy (tilt, heading, place: all from mocap) is old.
    # Measured on the robot against the trunk IMU (pelvis pitch and roll, cross-correlation in HOLD and in strokes): 0-25 ms
    # on 2026-11-23, 75-100 ms on 2026-11-30, when ft48 137000 and ft89 159000 both rocked forwards and backwards between
    # strokes (pelvis 2 cm peak to peak at 0.85 Hz, more than 1 cm inside a second in 50% of the HOLD time; 9-19% in the
    # sessions before; ft89 kept it up for 90 s without a ball). In this simulator the same checkpoints do it as soon as
    # the pose is late (tools/hold_rock.py, ft48 137000, command delay one tick: 15% of the time with the pose on time,
    # 43% with it one tick late, 79% with two): the policy answers the tilt it reads with 10 deg of ankle command per deg,
    # and a late tilt turns that from damping into pumping. Until now every environment saw the pose of the current tick.
    # Each episode draws a whole number of ticks from this range and the frame carries the base pose of that many ticks
    # ago (gyro, joints, the strike clock and the target stay live; a dropout still freezes the pose). (0, 0) = off, and
    # the tape then has no entry for it.
    mocap_delay_ticks: tuple[int, int] = (0, 0)
    # The late pose only while the robot holds (2026-11-30). Trained with the pose late everywhere (ft104, ft106, ft107) the far
    # (step) strokes fell from the first checkpoint on (Supergate far backhand 424 -> 375-380 of 598 at 161000; on the ft102
    # line forehand 540 -> 499, backhand 468 -> 440): at the edge of its reach, pelvis moving, a policy that cannot know how old
    # its tilt is leans less (waist pitch at the far backhand strike 8.6 -> 5.8-6.0 deg in Gate3). The rocking is a matter of
    # the hold. True: the frame carries the late pose only on hold ticks and the current one during a stroke.
    mocap_delay_hold_only: bool = False
    # Tilt from the pelvis IMU (2026-12-14; user: "直接用imu起来还是不行 估计要训练也这么做 然后要有点噪声"). The Runner switch
    # HOPE_BASE_TILT_FROM_IMU (tools/gate3/runner_build8_imu_tilt.patch) builds the policy's base attitude as
    # yaw(mocap) (x) tilt(IMU): roll and pitch are the IMU's - of this tick, not late, not frozen by a mocap dropout, free of
    # the mocap's ground-plane error - while heading and position stay the mocap's (late, held, biased as before). No
    # training world had that mix: the whole pose was late by one delay, so a policy could read its tilt and its place as
    # one sample. ``imu_tilt_probability``: share of the episodes whose frame is built that way; the other episodes keep the
    # mocap attitude. The IMU's errors in those episodes: a constant mounting angle against the pelvis link (the episode's
    # ``mocap_rpy`` roll / pitch draw: one bias per robot, whatever its source), a slow wander of roll / pitch
    # (``imu_tilt_drift`` rad, standard deviation of a first-order process with time constant ``imu_tilt_drift_s``; an
    # attitude filter leans on the accelerometer and so on the body's acceleration; measured on the robot at rest: +-0.07 deg,
    # in strokes not measurable from the logs) and the white noise of ``mocap_rpy_noise`` on every tick. The IMU sample has
    # the age of the gyro's (``state_age_s``). 0 = off: no draw, no tape entry.
    imu_tilt_probability: float = 0.0
    imu_tilt_drift: tuple[float, float] = (0.004363, 0.004363)
    imu_tilt_drift_s: float = 1.0
    # White noise on the gravity vector the frame reads from the IMU, per component and tick, uniform +- this (2026-12-15;
    # user: look at what Unitree's open training does with the IMU first). unitree_rl_gym / unitree_rl_lab / unitree_rl_mjlab
    # read the IMU's quaternion as it comes (no filter), observe the gravity vector in the pelvis frame and train with uniform
    # +-0.05 on each of its components every step (+-0.2 rad/s on the gyro, as ``noise_gyro`` here) - and with no bias, no
    # mounting angle, no drift and no delay on it. +-0.05 is ~1.65 deg rms per tick, eight times ``mocap_rpy_noise``; it is
    # not what the sensor does (tick noise measured on the robot 0.003-0.008 deg) but it keeps a policy from acting on one
    # sample of its tilt. Only in the episodes on the IMU (``imu_tilt_probability``), scaled down in a quiet world like
    # every sensor noise. 0 = off: no draw.
    imu_gravity_noise: float = 0.0
    # Age of the joint state and the gyro in the frame, seconds: each episode draws one value from this range and its frames
    # carry gyro / joint positions / joint velocities as they were that long before the tick (SimCfg.state_snapshots must be
    # on; at most 0.015). Until 2026-12-11 every frame had the state of the tick's very end. In Gate3 the Runner's joint
    # state is 4 ms old in most launches and 12 ms in some; the 12 ms launches return 6-13 fewer of ~110 balls with the
    # same commands (returns go long), and Supergate with the state n ms old gives 622 / 613 / 601 / 585 of 726 human
    # balls at 0 / 4 / 8 / 12 ms (ft172 199000, exact commands). The robot's age is not known. (0, 0) = off: no draw, no
    # tape entry. The base pose keeps its own delay (``mocap_delay_ticks``); commands, clock and target are live.
    state_age_s: tuple[float, float] = (0.0, 0.0)
    target_bias: float = 0.003
    target_noise: float = 0.003
    # The Planner's prediction of the strike is off. On the real sessions of 2026-11-21 (tools/real/commit_replay.py)
    # the command sent 0.40 s ahead missed the real ball at the strike plane by 30 ms / 3.3 cm (y) / 3.5 cm (z)
    # (spread; the miss is 6.8 cm in the median), 19 ms / 2.8 / 2.5 cm at 0.25 s, 11-13 ms / 2 / 1.6 cm at
    # 0.10-0.15 s: it predicts through the bounce. Strokes whose contact was 30 ms or more from the commanded
    # time landed 48% (86% within 15 ms). ``target_error`` = (s, m, m) at 0.40 s of notice, scaled by
    # 0.3 + 0.7 * notice / 0.40: what the actor is told (strike time, target y and z) is off by a draw of it for
    # the whole stroke, the rewards keep the true strike. Alone it can only teach the actor to hedge.
    target_error: tuple[float, float, float] = (0.0, 0.0, 0.0)
    # ... unless the command is refined: at U(lo, hi) seconds before the true strike the error is replaced by a
    # draw of ``target_refine_error`` (a Planner that sends the stroke again once it has seen the bounce; the
    # Runner would have to accept it mid-swing: today the target is frozen at engage). (0, 0) = never.
    target_refine_tts: tuple[float, float] = (0.0, 0.0)
    target_refine_error: tuple[float, float, float] = (0.012, 0.020, 0.018)
    # ... or streamed (SMASH, arXiv 2604.01158, Eq. 14: the strike command is observed every step with Gaussian noise
    # whose size shrinks with the time to the strike). ``target_stream_s`` > 0: the error the actor is told is
    # ``target_error`` * s(tts) * z, s(tts) = 0.1 + 0.9 * tts / 0.35 (capped at 0.45 s; the measured sizes: 1 at
    # 0.33-0.40 s, 0.7 at 0.25 s, 0.5 at 0.15 s, 0.4 at 0.10 s, which still holds the 1 cm floor of the measurement)
    # and z a unit Gaussian per stroke and axis that wanders with this correlation time (successive fits share
    # most of their samples: the Planner's error does not jump from tick to tick), plus ``target_stream_white`` of
    # the size as white noise per tick. Needs a Planner that keeps sending the stroke and a Runner that keeps
    # taking it (position, time): today one command is frozen at engage. 0 = one error for the whole stroke.
    target_stream_s: float = 0.0
    target_stream_white: float = 0.2
    # ... or as it really arrives (2026-12-01). ``target_trace`` = an npz of tools/real/revision_traces.py: per real stroke the
    # error (arrival time s, y m, z m) of the command in force at 0.50, 0.48, ..., 0.04 s before the ball's real arrival, the
    # real Planner fitting on after its commit on the recorded balls of the robot sessions. Nobody knows what ball the
    # opponent plays: the commit is within 50 ms and 8 cm for 68% of those strokes, the fit 0.30 / 0.20 / 0.10 s before the
    # arrival for 79 / 86 / 88%, and it arrives in jumps (6-7% of the strokes move by more than 20 ms or 3 cm in a tick).
    # Each stroke draws one trace (y mirrored at random) and the actor is told the true strike plus that trace's error at
    # the current time to the strike; before the trace's own commit, the commit's error. ``target_trace_floor_s``: the
    # Runner freezes the command this long before the strike (the error of that instant stays). Rewards and the
    # reference keep the true strike. ``target_trace_probability``: share of strokes that get a trace (the others an
    # exact command). Replaces ``target_error`` when set.
    # The ball is somewhere else than first announced, and the actor is TOLD so (2026-12-01). A Planner that keeps fitting
    # the flight corrects its command during the swing; measured on ft118 (tools/strike_bias.py with a one-step trace): of a
    # 4 cm correction that arrives 0.30 / 0.24 / 0.20 / 0.16 / 0.12 / 0.08 s before the strike the racket takes up
    # 97 / 85 / 70 / 52 / 32 / 17% (backhand), of a 30 ms one 92 / 77 / 63 / 50 / 37 / 27%. Training on WRONG commands
    # (target_error, target_stream_s, target_trace: ft62, ft64, ft121, ft124) only cost accuracy. Here nothing the actor is
    # told is wrong: with ``target_move_probability`` a stroke's true target moves once, U(``target_move_tts``) seconds
    # before the strike, by N(0, ``target_move_std``) in y and z (clipped at two sigma, kept on the stroke's own side); the
    # observation, the rewards and the landing model all follow from that tick on. The reference pose stays the question's.
    target_move_probability: float = 0.0
    target_move_tts: tuple[float, float] = (0.08, 0.30)
    target_move_std: tuple[float, float] = (0.03, 0.03)
    # How the command answers such a move (tools/move_response.py, ft118 and ft125 alike, move 0.12 s before the strike):
    # nothing for one tick, then the aim of the commanded pose climbs over three to four ticks (0.25 / 0.51 / 0.70 / 0.78
    # of a metre per metre) to about twice the settled value: the shape the second-difference term (``action_accel``)
    # pays for. ft125 (moves only) did not change it by 0.01. ``target_move_smooth`` < 1: the share of the smoothness
    # terms waist and right arm keep during the ``target_move_smooth_s`` after a move, so that the command may jump to
    # the new aim. ``torque_limit`` is untouched: it is what keeps the jump inside the motors.
    target_move_smooth: float = 1.0
    target_move_smooth_s: float = 0.08
    # ft126 (moves + that relief) did not change the answer either. Why (2026-12-01): the plant can do it (move_response.py
    # push=6: with the command pushed six times the pose change for two to three ticks the racket takes up 0.75-1.0 of a
    # move that comes 0.12 s before the strike, the policy 0.23; mean torque asked 0.58 -> 0.64 of the limit), but the
    # objective does not pay for it (tools/move_objective.py, the policy update's own rollout with such a push added): the
    # strike terms gain 0.03-0.10 of a window's 9.3 while ``direct_arm``, ``direct_action`` and ``direct_waist_roll`` lose
    # 0.05-0.21, because the reference pose stays the question's: every correction is a departure from it.
    # ``target_move_follow_s`` > 0: the reference of a direct stroke follows the move. Its strike pose is shifted by the
    # least weighted joint travel (``target_move_follow_weights``: waist yaw, roll, pitch, then the right arm from the
    # shoulder pitch to the wrist yaw) that carries the racket of the strike pose by the move with its face unturned, and
    # the shift comes in over ``target_move_follow_s`` (a smooth step whose rate is in the reference velocity, so that
    # ``direct_action``'s lead asks the command to go ahead). The plant's own best answer takes about 0.10 s.
    target_move_follow_s: float = 0.0
    target_move_follow_weights: tuple[float, ...] = (0.3, 0.1, 0.1, 1.0, 1.0, 0.3, 1.0, 0.5, 0.5, 0.5)
    # Corrections that cross a stroke boundary (2026-12-09). The policy reads the stroke from where the ball is, and a
    # training move stays on its stroke's side: a correction that carries the command over a lateral boundary (step
    # forehand | stand forehand | step to the right | stand backhand | step backhand) is something no stroke has seen.
    # Supergate, real Planner traces, ft172 199000 on the robot-like plant (general suite, scratch probe/trace_loss.py):
    # the 100 strokes of 1200 whose first and last command lie on different sides of a boundary come back 71% with the
    # stream against 89% told the last command from the start (exact 92%); 6 cm or closer to the split or to the
    # step-right band without crossing 63-76% against 74-85%; all others 85% against 88%. ``target_move_cross`` > 0:
    # a move may carry the target this far (m) beyond its stroke's lateral range; the stroke, its clip and its
    # reference stay the ones that were started.
    target_move_cross: float = 0.0
    # The frames the actor already holds (2026-12-09). The actor is given ten frames and each carries the target as it was
    # told at that tick: after a correction one frame says the new place and nine the old one, and the aim of the command
    # turns over three to four ticks (tools/move_response.py rewrite=1: with the stored frames' target columns shifted by
    # the move the racket takes up 0.61-0.66 of a move 0.16 s before the strike against 0.41-0.43, 0.45-0.49 against
    # 0.23-0.25 at 0.12 s, with no training). The Runner can do that shift (tools/supergate/stream_history.py,
    # ``SUPERGATE_STREAM_HISTORY=1``); a policy that is to be run that way is trained that way: with
    # ``target_move_history`` the collection and the policy update shift the target columns (103..105) of every stored
    # frame by the moves made since that frame was taken, so the history always reads as if the target had been where
    # it is now. Without a move nothing changes. Needs the Runner-side shift at deployment to pay.
    target_move_history: bool = False
    target_trace: str = ""
    target_trace_floor_s: float = 0.0
    target_trace_probability: float = 1.0
    # The strike time MOVES during the stroke (2026-11-29). With the Planner's stream the Runner takes every revision of
    # the flight until 0.04 s before the strike. Gate3, the full Monday pipeline, 636 real-session balls (ft48 137000 and
    # ft89 159000 alike): the strike time moves by 20-24 ms (sd) during the last 0.2 s; the final command is within
    # 1-2 cm of the ball, and every remaining loss has the racket 7-13 cm off it. The racket ends 1.4-1.5 cm behind per
    # 10 ms of late shift, along the commanded velocity (2.3 cm would be no reaction at all: the policy absorbs about
    # 37%), and strokes moved earlier by more than 20 ms land 86-87% against 93-95%. A noisy clock over a strike that
    # stays where it was (``target_stream_s``, ft64) leaves that lag unchanged: nothing there has to be caught up with.
    # ``retime_probability`` > 0: with this probability a stroke's strike moves once, ``retime_tts`` (lo, hi) seconds
    # before the NEW strike, by a draw of N(0, ``retime_shift_s``) rounded to control ticks (+ = later), at most
    # ``retime_max_s``. Clock, strike terms and what the actor is told jump to the new time on that tick. The reference
    # does not jump: its phase stays where it was and closes the gap along a smoothstep that ends ``retime_settle_s``
    # before the strike (phase = tts - shift * w(x), w = 3 x^2 - 2 x^3, x from 1 at the revision to 0), so the stroke
    # runs faster (or slower) for a while and arrives with the bank's strike pose and velocity at the new time. The
    # shift is cut so that the phase never runs faster than ``retime_rate`` (1.5 |shift| / span <= rate - 1): a later
    # one is not something a reference can show.
    retime_probability: float = 0.0
    retime_tts: tuple[float, float] = (0.08, 0.24)
    retime_shift_s: float = 0.022
    retime_max_s: float = 0.04
    retime_settle_s: float = 0.02
    retime_rate: float = 1.6
    delay_probability: float = 0.5  # odd environments: one-tick q_des FIFO for the episode
    # The arms' commands one tick behind the others' (2026-12-05). On the robot the torque a joint gives is the PD law on
    # the command of the tick before for the waist and the legs, and on the command of TWO ticks before for all fourteen
    # arm joints (tau_est[k] = kp (des[k-s] - q[k]) - kd qd[k]: s = 1 at R2 0.99 for waist / legs, s = 2 at R2 0.93-0.98
    # for shoulders and elbows; Runner traces of 2026-11-21 and 2026-12-05): the arms act 20 ms after the trunk. With that
    # in the simulator (tools/arm_delay_probe.py, fit6 plant) ft128 163000's stand backhand runs 1.06 / 1.11 / 1.09 x the
    # commanded speed left of the body (1.00 without; robot 0.95-0.99 / 1.08-1.12 / 1.02), 1.06 x on low balls, its
    # speed falls 3-4% per 10 ms through the strike and the forehand by the split swings 20 deg steep (15; robot 23).
    # Share of the episodes in which the arm joints execute the command of the tick before (``Task.executed``); in the
    # delay worlds above every joint already does.
    arm_delay_probability: float = 0.0
    # reward (per second; Table A.2 plus the strike interface)
    action_rate: float = -0.1
    joint_limit: float = -2.0
    # Command smoothness beyond the paper's rate term (which at -0.1 leaves a 20 Hz, 7 mrad idle
    # chatter free): the second difference of the raw action separates chatter from a fast but
    # smooth swing, and in HOLD the command has no reason to move at all.
    action_accel: float = -5.0
    hold_action_rate: float = -10.0
    # The same in the HOLD over a longer horizon. ``hold_action_rate`` counts the change from one tick to the next, so a
    # command swinging at 0.5 Hz costs it 1/250 of what the same swing at 8 Hz does. ft128 -> ft166 the commands of both
    # arms, the waist pitch and the hip pitch in the hold after a stroke grew 2-5x at 0.25-0.75 Hz (robot 2026-12-06: right
    # shoulder pitch 0.08 -> 0.42 deg rms, hip pitch 0.07 -> 0.57; the trunk sways with them), and ft169 (hold_action_rate
    # -100) did not change it. Freezing the arms or the waist in the simulator leaves the rest swinging (tools/hold_probe.py
    # freeze=): it is the whole balance loop hunting, not one joint.
    # ``hold_action_slow`` (weight, <= 0; 0 = off): the squared size of what is left of the commanded targets after their
    # running mean (time constant ``hold_action_slow_tau_s``) is taken out twice - a command at rest or creeping steadily
    # to its place costs nothing, a swing at 0.5 Hz nearly its whole square. rad2, summed over the joints whose names
    # hold one of ``hold_action_slow_joints`` (empty: every joint). Counted in the hold after a stroke once it is
    # ``hold_action_slow_after_s`` old (not before the first ball), and with ``quiet_probability`` > 0 in the quiet
    # worlds only, by 1 - their share of the noise: under the whole sensor noise the commands answer the noise and ft128
    # reads like ft166. Without sensor noise, robot-like plant, 4 s and more into the hold (hold_probe.py dwell=20 cmd=1
    # noise=0): ft128 3.2e-4 rad2 per tick (arms 1.0, waist 0.9, hips + knees 0.5, ankles 0.8), ft166 10.4e-4 (2.9 / 2.0
    # / 2.6 / 2.9). The trainer carries the means (``Trainer.a_slow``, ``slow_action``).
    hold_action_slow: float = 0.0
    hold_action_slow_tau_s: float = 0.7
    hold_action_slow_after_s: float = 1.0
    hold_action_slow_joints: tuple[str, ...] = ()
    # Tighter posture terms (core/tracking.py): feet against the teacher, pelvis height.
    feet_position: float = 1.0
    feet_position_std: float = 0.06
    feet_height: float = 0.5  # the lift of a step: 2 cm short is invisible at the 6 cm position scale
    feet_height_std: float = 0.025
    root_height: float = 0.5
    root_height_std: float = 0.04
    # Flat feet. Nothing scored a foot's orientation at a useful scale (the paper's 0.4 rad kernel over
    # 14 bodies), and in Gate3 the left foot came back from every backhand step toes-up by 12-16 deg,
    # 2 cm off the floor with the heel dragging; the teacher lifts it 4 cm with the sole level.
    # 0.5 removes it (largest toe-up 16 -> 5 deg). At the 0.465 m plane it cost table-edge contacts in Gate3's
    # rapid rally (docs/rally_20261118.md); at the 0.58 m plane there are none.
    feet_flat: float = 0.5
    feet_flat_std: float = 0.15
    # Station keeping. Over a 100-ball Gate3 rally (115 s without a reset; a training episode is 40 s)
    # the feet crept 5-8 cm towards the table and the robot turned 4-6 deg; the racket then clipped
    # the table edge before the ball on backhands (one run: 17 of 100 returns lost). The pelvis and the
    # feet are scored against the reference's world position, and the pelvis against its heading.
    # With them the pelvis stays within 1 cm over 100 balls and the turn drops to 2.6 deg on average (max 6).
    station: float = 0.5
    station_std: float = 0.04
    feet_station: float = 0.5
    feet_station_std: float = 0.05
    heading: float = 0.5
    heading_std: float = 0.08
    # The turn is carried by the feet: after 100 balls both soles pointed 4-5 deg left with the pelvis
    # (model_54000: pelvis 5.4 deg on average, 8 deg at most). The feet's world orientation is scored too.
    feet_heading: float = 0.5
    feet_heading_std: float = 0.10
    strike_window_s: float = 0.12
    racket_position: float = 3.0
    racket_position_std: float = 0.10
    racket_velocity: float = 2.0
    racket_velocity_std: float = 0.6
    racket_normal: float = 1.0
    racket_normal_std: float = 0.2
    # The racket point on the contact path at the scale of the blade (radius 8.5 cm). Between the two position
    # kernels (10 cm and 2 cm) a racket 3-7 cm off earns almost the same wherever it is: the narrow one is gone
    # (0.1 at 3 cm), the wide one changes by 0.17. On the high crossover backhands, where the pose is at the end
    # of the reach, every checkpoint from ft30 to ft38 struck 5.4-6.2 cm low whatever was changed underneath
    # (limit margin, gravity offset, shoulder ahead of its cubic, trunk roll in the pose): with one joint brought
    # up, elbow and pelvis gave the height back for velocity and face. At that distance the ball meets the rim:
    # 81-162 of 170 field balls of that kind returned, on differences of 2 cm.
    racket_blade: float = 2.0
    racket_blade_std: float = 0.045
    # Two-scale strike kernels: this share of each strike weight sits on a narrow Gaussian. The wide
    # one alone is flat near the target (0.95 of its maximum at 2.3 cm), so nothing pulled the
    # racket from "inside the hit tolerance" to the centre of the blade.
    strike_fine_share: float = 0.5
    racket_position_fine_std: float = 0.02
    racket_velocity_fine_std: float = 0.2
    racket_normal_fine_std: float = 0.06
    # Drive: the share of the commanded speed the racket has along the commanded direction, capped
    # at 1. The velocity kernels are flat beyond about 1 m/s of error, which is where a ball announced
    # 0.3 s ahead leaves the racket: it arrived in place (position within 7.5 cm for 67%) but nearly
    # at rest (velocity error 1.9 m/s), a block instead of a stroke. This term has a slope everywhere.
    # Only matters with the fast balls above; off with them.
    racket_drive: float = 0.0
    # Return: where the ball goes. The executed racket velocity and face normal are pushed through the
    # simulator's paddle model with the question's own incoming ball, and the outgoing ball velocity is
    # scored against the one the commanded stroke would give (two scales, like the strike kernels). The
    # separate velocity and normal kernels leave the face 4-13 deg off (0.3-0.5 m at the landing point)
    # nearly free; this term weighs every error by what it does to the ball (docs/returns_20261119.md).
    return_velocity: float = 1.0
    return_velocity_std: float = 0.5
    return_velocity_fine_std: float = 0.15
    # Landing: the same executed stroke flown to table height (``flight_landing``) against the landing
    # of the commanded stroke, which is the Planner's landing target up to its own 0.1 m residual. Two
    # scales again: the wide one pulls a ball that would leave the table back, the narrow one centres it.
    landing: float = 2.0
    landing_timing_weight: float = 0.0  # event cost on the executed early/nominal/late trajectory
    mesh_drift_calibration: str = ""
    recovery_weight: float = 0.0  # sustained braking and waist return after the contact window
    landing_timing_drift_m: float = 0.10
    landing_timing_aim_m: float = 0.30
    landing_timing_direct_aim_xy: tuple = ()  # optional station-relative landing for extra banks
    landing_std: float = 0.40
    landing_fine_std: float = 0.12
    # Steady face (2026-11-27). The racket's face direction should not be turning while the ball can arrive. A stroke
    # that swings the forearm about the elbow with a still wrist turns the face at the forearm's rate: ft48 137000 in
    # Gate3 on the real sessions' balls 220 deg/s at the strike (its bank's strike_dq: 230), main's model14200best
    # 65 deg/s (its wrist turns against the arm). A ball 10 ms early or late then meets a face 2.2 deg off against
    # 0.65; the Planner's arrival time is off by 30 ms on the robot. Reward on the rate of the face normal,
    # |omega x n|, inside ``racket_steady_window_s`` of the strike (0 = off; a bank whose strike_dq keeps the face is
    # made by tools/supergate/wrist_velocity.py --steady).
    racket_steady: float = 0.0
    racket_steady_std: float = 2.0  # rad/s
    racket_steady_window_s: float = 0.06
    # Share of the term the step strokes get. ft73 (the term on every stroke and the step backhand's strike_dq re-solved
    # as well) lost the far suite's backhands, 70.2 -> 59.7%, on well-announced balls too; 0 leaves the step strokes
    # as they were.
    racket_steady_step: float = 1.0
    # Swing direction (2026-12-05). The racket's velocity against the commanded DIRECTION, on a wide kernel. The velocity
    # kernels (0.6 and 0.2 m/s) are flat beyond about 1 m/s of error and ``racket_drive`` only asks for the speed ALONG
    # the command, so a stroke that has the commanded speed along the command and as much again upwards loses nothing
    # more by being 30 deg steep than by being 20: the stand forehand swings 25-33 deg up whatever elevation is
    # commanded (ft128 163000 and ft160 168000, Supergate on the robot-like plant: +13 deg over the command under 1.05 m,
    # +32 at 1.22 m and above; the robot on 2026-12-05: +11 .. +23 deg, and its forehand lands 0.3-0.5 m longer than
    # the backhand at one hit scale), while the backhand is within 3 deg. The term: exp(-angle^2 / std^2) of the angle
    # between the racket's velocity and the command, times the share of the commanded speed the racket has (capped at
    # 1: a slow racket in the right direction earns nothing), in the strike window. 0 = off.
    racket_swing: float = 0.0
    racket_swing_std: float = 0.6  # rad
    racket_swing_step: float = 0.0  # share of the term the step strokes get (see racket_steady_step)
    # Table keep-out. The table is not simulated; in Gate3 the blade rim clipped its near edge on
    # the upswing to low balls. Station-relative edge and top (Gate3: station x -0.50, edge 0, top 0.76).
    # ``table_edge_x`` is how far the station is behind the table edge: 0.50 in Gate3's own profile, 0.58 when
    # the robot is placed so that the 0.58 m deploy plane is the table edge (the user's set-up, 2026-11-19).
    table_edge_x: float = 0.58
    table_top_z: float = 0.76
    table_clearance: float = 0.005
    table_keepout: float = -6.0
    table_keepout_std: float = 0.015
    blade_radius: float = 0.085
    # Actuator and joint-range keep-outs: what a stroke may not buy its return with (the user, 2026-11-21:
    # "不要把 reversal 等超限带回来").
    # ``torque_limit``: the PD torque the command asks for at the start of a tick, kp (q_des - q) - kd qd, as a
    # share of the motor's limit; the square of what is above ``torque_limit_margin``, summed over joints. The
    # simulators clamp the torque, so a command far beyond the limit costs nothing there, and the short-notice
    # urgency of ft46/ft47 (smoothness relief on waist and arm) bought its returns that way: in Supergate main
    # 69-75% of the strokes announced under 0.30 s then asked for more than a motor has (median peak 1.17 of
    # the limit, wrist yaw 6 N m and elbow 24 N m first), against 0-7% before. A command riding at the limit
    # moves the joint as fast as one beyond it.
    torque_limit: float = 0.0
    torque_limit_margin: float = 0.8
    # Share of the term the step strokes get (2026-11-27). With the term on every stroke ft83 (-10, margin 0.8) kept the
    # stand strokes and Supergate's far suite but lost Gate3's step scene, 84 -> 64 of 100 (step forehand 22 -> 9 of 30):
    # a step in the rapid sequence needs the torque. 0 prices the stand strokes only.
    torque_limit_step: float = 1.0
    # ``range_keepout``: joints within ``range_keepout_margin`` of their hard range or beyond it (MJCF joint
    # range; the q_des limits are 0.9 of it and ``joint_limit`` is linear and weak past them). Since the bank's
    # poses use the trunk's roll (ft39) the waist roll of every step forehand swung to 0.365 rad against the
    # 0.349 rad stop, the command already at the opposite limit.
    # ``range_keepout_joints``: joint-name fragments the keep-out is confined to (empty: every joint). A margin wider
    # than the q_des limits' own 0.035 rad on every joint (ft53: -12, 0.04) also pushed the ankle rolls off their
    # command limit, where the stance foot of a step rides (344 ticks per 100-ball step scene, inside the range):
    # the left step stopped lifting the foot (30 -> 12 of 31) and far balls fell 73.6 -> 70.0%.
    range_keepout: float = 0.0
    range_keepout_margin: float = 0.02
    range_keepout_lookahead_s: float = 0.0  # project joint travel before scoring the reserve
    range_keepout_std: float = 0.02
    range_keepout_joints: tuple[str, ...] = ()
    # Trunk (pelvis and torso) orientation against the teacher, at a tight scale.
    trunk_upright: float = 0.5
    trunk_upright_std: float = 0.12
    termination_softness: float = 0.05
    direct_window_adapter: str = ""  # direct-bank corrections at specific notice ticks
    window_adapter: str = ""  # optional clip-bank trajectory corrections from build_window_adapter.py


# Official ground-stand PD gains by joint (a3_policy_parameters.hpp, a3_pd_stand_kps / a3_pd_stand_kds; neck 40 / 2).
STAND_KP = dict(waist_yaw=400, waist_roll=500, waist_pitch=500, shoulder_pitch=200, shoulder_roll=200, shoulder_yaw=100,
                elbow=200, wrist_roll=100, wrist_pitch=50, wrist_yaw=50, hip_pitch=1500, hip_roll=400, hip_yaw=300,
                knee=2000, ankle_pitch=500, ankle_roll=500, head_yaw=40, head_pitch=40)
STAND_KD = dict(waist_yaw=4, waist_roll=4, waist_pitch=4, shoulder_pitch=2, shoulder_roll=2, shoulder_yaw=1,
                elbow=1, wrist_roll=1, wrist_pitch=1, wrist_yaw=1, hip_pitch=8, hip_roll=7, hip_yaw=7,
                knee=8, ankle_pitch=5, ankle_roll=5, head_yaw=2, head_pitch=2)


def stand_gains(joints=a3.JOINTS):
    """Official stand ``kp``, ``kd`` in the order of ``joints``."""
    key = lambda n: n.removesuffix("_joint").removeprefix("left_").removeprefix("right_")  # noqa: E731
    return [float(STAND_KP[key(n)]) for n in joints], [float(STAND_KD[key(n)]) for n in joints]


def handoff_weight(elapsed, duration):
    """Weight of the stand controller ``elapsed`` seconds into the entry: 1 -> 0 on a smootherstep."""
    u = (elapsed / max(duration, 1e-9)).clamp(0.0, 1.0)
    return 1 - 10 * u ** 3 + 15 * u ** 4 - 6 * u ** 5


def paddle_contact(v_in, v_racket, normal, spin, radius=0.02, with_spin=False):
    """Outgoing ball velocity of the simulator's paddle model (``PredictPaddleContact`` in
    gate3_ball_contact_model.h, the same model the bank's ``outgoing_velocity`` comes from), batched."""
    n = normal / (normal.norm(dim=-1, keepdim=True) + 1e-9)
    n = torch.where(((v_in - v_racket) * n).sum(-1, keepdim=True) > 0, -n, n)
    rel = v_in + torch.cross(spin, -radius * n, dim=-1) - v_racket
    ns = (rel * n).sum(-1, keepdim=True)
    tan = rel - ns * n
    ts, nsp = tan.norm(dim=-1, keepdim=True), ns.abs()
    e = (0.759 * torch.exp(-0.0441 * nsp)).clamp(0.05, 0.95)
    impulse = torch.minimum(0.52 * ts, 0.5 * (1 + e) * nsp)
    d_tan = -tan * impulse / (ts + 1e-9)
    v_out = v_in - (1 + e) * ns * n + d_tan
    if not with_spin:
        return v_out
    return v_out, spin - torch.cross(n, d_tan, dim=-1) / (2.0 / 3.0 * radius)


def flight_landing(p0, v, w, table_z=0.78, steps=36, dt=0.03, drag=0.12453915600992894, magnus=0.00379260504480258):
    """Where a ball launched from ``p0`` with velocity ``v`` and spin ``w`` comes down to table height
    (ball centre ``table_z``): (B, 2), station-relative like ``p0``. The simulator's flight model
    (quadratic drag, Magnus) on a fixed 30 ms grid with the crossing solved inside its step: accurate to
    about a centimetre, differentiable, and the same error for the two landings a reward compares. The net is
    not modelled: a ball that would hit it just lands short. A ball still in the air after ``steps``
    is taken where it is."""
    g = torch.zeros_like(p0)  # built on the device: nothing may be copied from the host inside a captured update
    g[:, 2] = -9.81
    p, landed, where = p0, torch.zeros_like(p0[:, 0], dtype=torch.bool), p0[:, :2]
    for _ in range(steps):
        half = v + 0.5 * dt * (g - drag * v.norm(dim=-1, keepdim=True) * v + magnus * torch.cross(w, v, dim=-1))
        a = g - drag * half.norm(dim=-1, keepdim=True) * half + magnus * torch.cross(w, half, dim=-1)  # midpoint rule
        v_next = v + a * dt
        p_next = p + 0.5 * (v + v_next) * dt
        cross = (~landed) & (p_next[:, 2] <= table_z) & (v_next[:, 2] < 0)
        # inside the step the ball follows p + v tau + a tau^2 / 2: solve its height for the table
        h = (p[:, 2] - table_z).clamp_min(0.0)
        # Bound the inactive square-root derivative for backpropagation through flight,
        # and use the linear solution in a step with negligible vertical acceleration.
        root = (v[:, 2].square() - 2 * a[:, 2] * h).clamp_min(1e-12).sqrt()
        curved = a[:, 2].abs() > 1e-8
        tau = torch.where(curved, (-v[:, 2] - root) / torch.where(curved, a[:, 2], 1.),
                          h / (-v[:, 2]).clamp_min(1e-8)).clamp(0.0, dt)
        where = torch.where(cross[:, None], p[:, :2] + v[:, :2] * tau[:, None] + 0.5 * a[:, :2] * tau[:, None].square(), where)
        landed = landed | cross
        p, v = p_next, v_next
    return torch.where(landed[:, None], where, p[:, :2])


class PushForce:
    """The push forces of TaskCfg.push_force_rate: per robot what is left of its running push (ticks), its age, its
    force at full size (N, world x / y) and how far over the torso's centre of mass it acts (m)."""

    WRENCH = 5  # what the dynamics model is told: the force (3) and its moment (2) in the root frame

    def __init__(self, n, device, cfg, dt):
        self.cfg, self.dt = cfg, dt
        self.left = torch.zeros(n, dtype=torch.long, device=device)
        self.age = torch.zeros(n, dtype=torch.long, device=device)
        self.force = torch.zeros(n, 2, device=device)
        self.above = torch.zeros(n, device=device)
        self.ticks = 0  # robot ticks under a force so far

    def reset(self, ids):
        self.left[ids] = 0

    def step(self, eligible, rand=None):
        """One tick. ``eligible`` (N,) bool: a push may start or go on (the reference is in a hold); ``rand`` (N, 5)
        uniform [0, 1): does one start, how long, how large, where to, how high (drawn here when None). Returns the
        force of this tick (N, 2; N, world x / y) and its height over the torso's centre of mass (N,)."""
        cfg, dt = self.cfg, self.dt
        n = len(self.left)
        u = torch.rand(n, 5, device=self.left.device) if rand is None else rand
        ramp = max(1, int(round(cfg.push_force_ramp_s / dt)))
        self.left = torch.where(eligible, self.left, self.left.clamp(max=ramp))  # a push ends with the hold
        start = eligible & (self.left == 0) & (u[:, 0] < cfg.push_force_rate * dt)
        lo, hi = cfg.push_force_s
        ticks = torch.round(lo * (hi / lo) ** u[:, 1] / dt).long().clamp(min=1)
        top = torch.where(ticks * dt > cfg.push_force_long[0], min(cfg.push_force[1], max(cfg.push_force_long[1], cfg.push_force[0])), cfg.push_force[1])
        size = cfg.push_force[0] + (top - cfg.push_force[0]) * u[:, 2]
        angle = 2 * math.pi * u[:, 3]
        self.left = torch.where(start, ticks, self.left)
        self.age = torch.where(start, torch.zeros_like(self.age), self.age)
        self.force = torch.where(start[:, None], torch.stack((size * torch.cos(angle), size * torch.sin(angle)), -1), self.force)
        self.above = torch.where(start, cfg.push_force_above[0] + (cfg.push_force_above[1] - cfg.push_force_above[0]) * u[:, 4], self.above)
        on = self.left > 0
        scale = torch.minimum((self.age + 1).float(), self.left.float()).clamp(max=ramp) / ramp * on
        self.age = self.age + on.long()
        self.left = (self.left - 1).clamp(min=0)
        self.ticks += int(on.sum())
        return self.force * scale[:, None], self.above

    @staticmethod
    def wrench(s, force, above):
        """What the dynamics model is told (N, 5): the force in the root frame over 50 N and its moment about the
        torso's centre of mass (the height times the force's x / y there) over 10 Nm."""
        R = quat_to_matrix(s[:, 3:7])
        f = (R.transpose(-1, -2) @ torch.cat((force, torch.zeros_like(force[:, :1])), -1)[..., None])[..., 0]
        return torch.cat((f / 50.0, above[:, None] * f[:, 0:2] / 10.0), -1)


def stance_turn_step(yaw, left, eligible, cfg, dt, rand, draw):
    """One tick of the stance turns (TaskCfg.stance_turn_rate). ``yaw`` (N,) heading of each robot, ``left`` (N,) what
    is left of its turn (rad, signed; 0 = none), ``eligible`` (N,) bool: the reference is in the hold after a stroke.
    ``rand`` and ``draw`` are uniform [0, 1) numbers per robot (does a turn start; how far). Returns (the turn of
    this tick per robot, the new ``left``): a turn ends with the hold, a new one starts at ``stance_turn_rate`` per
    second towards a heading inside +-``stance_turn_limit``, and runs at ``stance_turn_speed``."""
    left = torch.where(eligible, left, torch.zeros_like(left))
    start = eligible & (left == 0) & (rand < cfg.stance_turn_rate * dt)
    goal = (yaw + (2 * draw - 1) * cfg.stance_turn).clamp(-cfg.stance_turn_limit, cfg.stance_turn_limit)
    left = torch.where(start, goal - yaw, left)
    step = left.clamp(-cfg.stance_turn_speed * dt, cfg.stance_turn_speed * dt)
    return step, left - step


def stance_turn_return_step(yaw, left, total, phase, eligible, remain, cfg, dt, rand, draw):
    """One tick of the stance turns that are undone inside the hold (TaskCfg.stance_turn_return). Per robot: ``yaw``
    heading, ``left`` what is left of the running leg (rad, signed), ``total`` the turn made so far in this hold,
    ``phase`` 0 = no turn yet / 1 = turned out (or on the way) / 2 = on the way back or back, ``eligible`` the
    reference is in the hold after a stroke, ``remain`` seconds until that hold ends; ``rand`` / ``draw`` uniform
    [0, 1) (does a turn start; how far). Returns (the turn of this tick, left, total, phase)."""
    speed = cfg.stance_turn_speed
    zero = torch.zeros_like(left)
    left, total = torch.where(eligible, left, zero), torch.where(eligible, total, zero)
    phase = torch.where(eligible, phase, torch.zeros_like(phase))
    room = ((remain - cfg.stance_turn_stay_s) * 0.5 * speed).clamp(min=0.0)  # the largest turn there is time to make and undo
    start = eligible & (phase == 0) & (rand < cfg.stance_turn_rate * dt) & (room > 0.02)
    goal = (yaw + (2 * draw - 1) * cfg.stance_turn).clamp(-cfg.stance_turn_limit, cfg.stance_turn_limit)
    left = torch.where(start, torch.maximum(torch.minimum(goal - yaw, room), -room), left)
    phase = torch.where(start, torch.ones_like(phase), phase)
    back = eligible & (phase == 1) & (remain <= (total + left).abs() / speed + 2 * dt)
    left = torch.where(back, -total, left)
    phase = torch.where(back, torch.full_like(phase, 2), phase)
    step = left.clamp(-speed * dt, speed * dt)
    return step, left - step, total + step, phase


def _envelope(t, T):
    """Cubic Hermite bump of the arm adapter: value/slope weights of (delta_q, delta_dq)."""
    pre = t < 0
    u = torch.where(pre, (t + T) / T, t).clamp(0.0, 1.0)
    a = torch.where(pre, 3 * u * u - 2 * u ** 3, 1 - 3 * u * u + 2 * u ** 3)
    b = torch.where(pre, (u ** 3 - u * u) * T, u ** 3 - 2 * u * u + u)
    da = torch.where(pre, (6 * u - 6 * u * u) / T, 6 * u * u - 6 * u)
    db = torch.where(pre, 3 * u * u - 2 * u, 3 * u * u - 4 * u + 1)
    inside = (t > -T) & (t < 1.0)
    return [torch.where(inside, x, torch.zeros_like(x)) for x in (a, b, da, db)]


class FourStrokeTask:
    dt = 0.02

    def __init__(self, sim, cfg: TaskCfg | None = None, seed: int = 0):
        self.sim, self.cfg = sim, cfg or TaskCfg()
        cfg, dev, N = self.cfg, sim.device, sim.N
        self.N, self.device = N, dev
        f32 = dict(dtype=torch.float32, device=dev)
        self.gen = torch.Generator(device=dev).manual_seed(seed + 1)
        self.kin = Kinematics(sim.model, a3.JOINTS).to(dev)
        self.track = torch.tensor(self.kin.index(TRACKED), device=dev)  # device index: capture-safe
        self.feet = torch.tensor([TRACKED.index(n) for n in a3.FEET], device=dev)  # positions inside ``track``
        self.trunk = torch.tensor([TRACKED.index("pelvis_link"), TRACKED.index("torso_Link")], device=dev)
        # tracked bodies above the waist (1) and below (0): what a stroke without a pose leaves unscored
        self.upper = torch.tensor([float(n == "torso_Link" or "shoulder" in n or "elbow" in n or "wrist" in n) for n in TRACKED], device=dev)
        self.wrist = self.kin.names.index("right_wrist_yaw_Link")
        site = sim.model.site(a3.RACKET_SITE)
        if sim.model.body(int(site.bodyid[0])).name != "right_wrist_yaw_Link":
            raise ValueError("racket site must be mounted on right_wrist_yaw_Link")
        self.racket_offset = torch.tensor(site.pos, **f32)
        # Points that must stay clear of the table, in the wrist frame: eight on the blade rim (the
        # blade lies in the wrist x-z plane, its normal is +-y), the handle end and the hand.
        angle = torch.arange(8, **f32) * (math.pi / 4)
        rim = torch.stack((torch.cos(angle), torch.zeros(8, **f32), torch.sin(angle)), -1) * cfg.blade_radius
        self.keepout_local = torch.cat((self.racket_offset[None] + rim, torch.tensor(
            [[0.060, 0.019, -0.095], [0.0, 0.0, 0.0]], **f32)))
        # --- action contract -------------------------------------------------------------
        self.default_q = torch.tensor(a3.DEFAULT_Q, **f32)
        self.scale = torch.tensor(a3.ACTION_SCALE, **f32)
        # rad of commanded target per unit of action, on the joints ``hold_action_slow`` counts (0 elsewhere)
        self.slow_scale = self.scale * torch.tensor(
            [float(not cfg.hold_action_slow_joints or any(k in n for k in cfg.hold_action_slow_joints)) for n in a3.JOINTS], **f32)
        self.soft_lo, self.soft_hi = torch.tensor(a3.QDES_LO, **f32), torch.tensor(a3.QDES_HI, **f32)
        # motor torque limits and hard joint ranges, deploy joint order (TaskCfg.torque_limit, range_keepout)
        self.effort = torch.tensor([float(sim.model.actuator(n + "_pd").forcerange[1]) for n in a3.JOINTS], **f32)
        hard = [sim.model.joint(n).range for n in a3.JOINTS]
        self.hard_lo, self.hard_hi = torch.tensor([float(r[0]) for r in hard], **f32), torch.tensor([float(r[1]) for r in hard], **f32)
        self.active = torch.ones(NJ, **f32)
        self.active[list(HEAD)] = 0.0
        self.keepout = self.active * torch.tensor(
            [float(not cfg.range_keepout_joints or any(k in n for k in cfg.range_keepout_joints)) for n in a3.JOINTS], **f32)
        self.arm = torch.tensor(RIGHT_ARM, device=dev)
        self.left_arm = torch.tensor(LEFT_ARM, device=dev)
        self.both_arms = torch.tensor(LEFT_ARM + RIGHT_ARM, device=dev)
        self.hip_roll = torch.tensor([a3.JOINTS.index(f"{side}_hip_roll_joint") for side in ("left", "right")], device=dev)
        self._stroke_cols = torch.zeros(13 + 2 * NJ, dtype=torch.bool, device=dev)  # state columns of the stroke joints
        for j in (2, 5, 8) + RIGHT_ARM:
            self._stroke_cols[13 + j] = self._stroke_cols[13 + NJ + j] = True
        self.stroke_joints = torch.tensor((2, 5, 8) + RIGHT_ARM, device=dev)  # waist yaw/roll/pitch and the right arm
        offset = (torch.rand(N, NJ, generator=self.gen, **f32) * 2 - 1) * cfg.joint_offset
        self.q0 = self.default_q[None] + offset  # per-env action zero and joint_pos observation origin
        # --- clips -> reference states ----------------------------------------------------
        assets = WBT / cfg.assets
        manifest = json.loads((assets / "manifest.json").read_text())
        if list(manifest["joint_order"]) != list(a3.JOINTS) or int(manifest["strike_frame"]) != STRIKE_FRAME:
            raise ValueError("clip manifest does not match the A3 joint order / strike frame")
        clips = []
        for name in FAMILIES:
            z = np.load(assets / f"{name}.npz")
            if z["joint_pos"].shape != (LAST_FRAME + 1, NJ):
                raise ValueError(f"unexpected clip shape in {name}")
            quat = torch.tensor(z["body_quat_w"][:, 0])
            w_b = (quat_to_matrix(quat).transpose(-1, -2) @ torch.tensor(z["body_ang_vel_w"][:, 0])[..., None])[..., 0]
            clips.append(torch.cat((torch.tensor(z["body_pos_w"][:, 0]), quat, torch.tensor(z["body_lin_vel_w"][:, 0]),
                                    w_b, torch.tensor(z["joint_pos"]), torch.tensor(z["joint_vel"])), -1))
        self._jam_legs = None  # the clip row the step_cross rows take root, legs and left arm from (None: the other side's)
        if cfg.jam_clip:
            path = Path(cfg.jam_clip)
            if not path.is_absolute() and not path.exists():
                path = Path(__file__).resolve().parents[2] / path
            z = np.load(path, allow_pickle=False)
            if z["joint_pos"].shape != (LAST_FRAME + 1, NJ):
                raise ValueError(f"unexpected clip shape in {path} (tools/supergate/jam_clip.py makes one)")
            if np.abs(z["joint_pos"][[0, -1]] - clips[1][0, 13:13 + NJ].numpy()).max() > 0.02:
                raise ValueError(f"{path} does not start and end in HOLD")
            quat = torch.tensor(z["body_quat_w"][:, 0])
            w_b = (quat_to_matrix(quat).transpose(-1, -2) @ torch.tensor(z["body_ang_vel_w"][:, 0])[..., None])[..., 0]
            clips.append(torch.cat((torch.tensor(z["body_pos_w"][:, 0]), quat, torch.tensor(z["body_lin_vel_w"][:, 0]),
                                    w_b, torch.tensor(z["joint_pos"]), torch.tensor(z["joint_vel"])), -1))
            self._jam_legs = len(clips) - 1
        self._far_legs, self._far_levels = None, 0  # the first clip row of ``far_clip``'s levels, and how many
        if cfg.far_clip:
            path = Path(cfg.far_clip)
            if not path.is_absolute() and not path.exists():
                path = Path(__file__).resolve().parents[2] / path
            z = np.load(path, allow_pickle=False)
            if z["joint_pos"].ndim != 3 or z["joint_pos"].shape[1:] != (LAST_FRAME + 1, NJ):
                raise ValueError(f"unexpected clip shape in {path} (tools/supergate/step_scale.py --levels makes one)")
            if np.abs(z["joint_pos"][:, [0, -1]] - clips[1][0, 13:13 + NJ].numpy()).max() > 0.02:
                raise ValueError(f"{path} does not start and end in HOLD")
            self._far_legs, self._far_levels = len(clips), len(z["joint_pos"])
            for i in range(self._far_levels):
                quat = torch.tensor(z["body_quat_w"][i, :, 0])
                w_b = (quat_to_matrix(quat).transpose(-1, -2) @ torch.tensor(z["body_ang_vel_w"][i, :, 0])[..., None])[..., 0]
                clips.append(torch.cat((torch.tensor(z["body_pos_w"][i, :, 0]), quat, torch.tensor(z["body_lin_vel_w"][i, :, 0]),
                                        w_b, torch.tensor(z["joint_pos"][i]), torch.tensor(z["joint_vel"][i])), -1))
        self.clip = torch.stack(clips).to(**f32)  # (4, 140, 75); a fifth row with ``jam_clip``, then ``far_clip``'s levels
        self.hold_ref = self.clip[1, 0].clone()
        self.hold_ref[7:13] = 0.0
        self.hold_ref[13 + NJ:] = 0.0
        self.T = torch.tensor(cfg.minimum_lead, **f32)
        self.L = torch.tensor(cfg.complete_lead, **f32)
        self.short_p = torch.tensor(cfg.short_notice_probability, **f32)
        self.short_any = bool(self.short_p.max() > 0)
        # --- question bank ----------------------------------------------------------------
        bank = np.load(assets / "physical_tuple_bank.npz")
        adapter = np.load(assets / "reference_adapter.npz")
        keep = np.flatnonzero(adapter["qualified"])
        family = adapter["family"][keep].astype(np.int64)
        pos = bank["target_position_offset"][keep]
        lead = np.ceil(np.minimum(bank["time_to_strike"][keep], 1.2 - 1e-5) / self.dt) * self.dt
        ok = lead + 1e-6 >= np.asarray(cfg.minimum_lead)[family]
        # Rows on the other side of the forehand | backhand split than their stroke are not asked: with
        # ``side_consistent`` they would be moved to the split, away from the target their reference was solved
        # for (none at the bank's own split, -0.275; a fifth of the stand forehands when it is moved to -0.34).
        right, split, left = cfg.side_bounds
        ok &= ~((family == 0) & (pos[:, 1] > split)) & ~((family == 1) & (pos[:, 1] < split))
        # ... and the same at the stand | step boundaries when those are moved (step forehand | -0.58 | stand
        # ... | +0.10 | step backhand in the bank; -0.68 and +0.44 with the step strokes of the extra bank).
        ok &= ~((family == 0) & (pos[:, 1] < right)) & ~((family == 2) & (pos[:, 1] > right))
        ok &= ~((family == 1) & (pos[:, 1] > left)) & ~((family == 3) & (pos[:, 1] < left))
        if cfg.jam_bounds:  # the stand backhand's rows inside the range of the step to the right
            ok &= ~((family == 1) & (pos[:, 1] < cfg.jam_bounds[1]))
        keep, family, pos, lead = keep[ok], family[ok], pos[ok], lead[ok]
        self.q_pos = torch.tensor(pos, **f32)
        self.q_vel = torch.tensor(bank["target_velocity"][keep], **f32)
        self.q_vin = torch.tensor(bank["incoming_velocity"][keep], **f32)  # the ball just before contact
        self.q_spin = torch.tensor(bank["incoming_spin"][keep], **f32)
        self.q_lead = torch.tensor(lead, **f32)
        self.q_dq = torch.tensor(adapter["delta_q"][keep], **f32)
        self.q_ddq = torch.tensor(adapter["delta_dq"][keep], **f32)
        self.q_family = torch.tensor(family, device=dev)
        from .landing_timing import load_drift_calibration
        from .stroke_window import STROKE_SPEED

        self.mesh_drift = None
        if cfg.mesh_drift_calibration:
            self.mesh_drift = torch.tensor(load_drift_calibration(cfg.mesh_drift_calibration), **f32)
        if not math.isfinite(cfg.recovery_weight) or cfg.recovery_weight < 0:
            raise ValueError("recovery_weight must be finite and nonnegative")
        self.stroke_speed = torch.tensor(STROKE_SPEED, **f32)
        self.timing_aim = None
        if not math.isfinite(cfg.range_keepout_lookahead_s) or cfg.range_keepout_lookahead_s < 0:
            raise ValueError("range_keepout_lookahead_s must be finite and nonnegative")
        if not math.isfinite(cfg.landing_timing_weight) or cfg.landing_timing_weight < 0:
            raise ValueError("landing_timing_weight must be finite and nonnegative")
        if cfg.landing_timing_weight > 0:
            if not all(math.isfinite(v) and v > 0 for v in (cfg.landing_timing_aim_m, cfg.landing_timing_drift_m)):
                raise ValueError("landing timing cost scales must be finite and positive")
            if cfg.landing_timing_direct_aim_xy and (len(cfg.landing_timing_direct_aim_xy) != 2
                    or not all(map(math.isfinite, cfg.landing_timing_direct_aim_xy))):
                raise ValueError("landing_timing_direct_aim_xy must contain two finite coordinates")
            aim = bank["intended_landing_xy"][keep] if "intended_landing_xy" in bank else np.full((len(keep), 2), np.nan)
            self.timing_aim = torch.tensor(aim, **f32)
        plane = (pos[:, 0] >= cfg.plane_x[0]) & (pos[:, 0] <= cfg.plane_x[1])
        low = pos[:, 2] <= cfg.low_z_max
        high = pos[:, 2] >= cfg.high_z_min
        self.pools, self.planes, self.lows, self.highs, self.edges = [], [], [], [], []
        for f in range(4):
            rows, slab = np.flatnonzero(family == f), np.flatnonzero((family == f) & plane)
            floor, top = np.flatnonzero((family == f) & low), np.flatnonzero((family == f) & high)
            if len(rows) < 64:
                raise ValueError(f"question pool of {FAMILIES[f]} is too small")
            # a sub-pool that the moved boundaries (side_bounds) leave nearly empty falls back to the stroke's rows
            self.pools.append(torch.tensor(rows, device=dev))
            self.planes.append(torch.tensor(slab if len(slab) >= 64 else rows, device=dev))
            self.lows.append(torch.tensor(floor if len(floor) >= 64 else rows, device=dev))
            self.highs.append(torch.tensor(top if len(top) >= 64 else rows, device=dev))
            y = pos[rows, 1]
            lo, hi = np.quantile(y, [0.1, 0.9])
            self.edges.append((torch.tensor(rows[y <= lo], device=dev), torch.tensor(rows[y >= hi], device=dev)))
        self.window_coeff = None
        if cfg.window_adapter:
            from .stroke_window import CENTERS, STROKE_JOINTS
            import hashlib
            with np.load(cfg.window_adapter, allow_pickle=False) as window:
                for key, filename in (("bank_hash", "physical_tuple_bank.npz"), ("adapter_hash", "reference_adapter.npz")):
                    if str(window[key]) != hashlib.sha256((assets / filename).read_bytes()).hexdigest():
                        raise ValueError(f"window adapter does not match {filename}")
                if not (np.allclose(window["minimum_lead"], cfg.minimum_lead) and
                        np.allclose(window["complete_lead"], cfg.complete_lead)):
                    raise ValueError("window adapter was fitted to a different clip clock")
                ids, coeff = window["ids"], window["coeff"]
                if (ids.ndim != 1 or ids.dtype.kind not in "iu" or len(np.unique(ids)) != len(ids) or
                        np.any(ids < 0) or np.any(ids >= len(adapter["qualified"])) or
                        coeff.shape != (len(ids), len(CENTERS), len(STROKE_JOINTS)) or not np.isfinite(coeff).all()):
                    raise ValueError("invalid window adapter rows")
                index = np.zeros(len(adapter["qualified"]), dtype=np.int64)
                index[ids] = 1 + np.arange(len(ids))
                self.window_index = torch.tensor(index[keep], device=dev)
                self.window_coeff = torch.tensor(np.concatenate([np.zeros((1, *coeff.shape[1:]), dtype=coeff.dtype), coeff]), **f32)
            self.window_centers = torch.tensor(CENTERS, **f32)
            self.window_joints = torch.tensor(STROKE_JOINTS, device=dev)
        self.bank_rows = int(len(keep))
        self.extra, self.extra_steps = None, False
        self.q_cross = torch.zeros(len(self.q_pos), dtype=torch.bool, device=dev)  # rows struck from the other side's step clip
        self.q_free = torch.zeros(len(self.q_pos), dtype=torch.bool, device=dev)  # rows of the extra bank without a strike pose
        self.q_far = torch.zeros(len(self.q_pos), **f32)  # rows struck from the turned step clip: their weight (TaskCfg.far_clip)
        if cfg.extra_bank and cfg.extra_probability > 0:
            files = [np.load(p if p.is_absolute() else Path(__file__).resolve().parents[2] / p)
                     for p in map(Path, cfg.extra_bank.split(","))]  # several files: comma-separated
            x = {k: np.concatenate([f[k] for f in files]) for k in (
                "qualified", "target_position_offset", "target_velocity", "incoming_velocity", "incoming_spin",
                "strike_q", "strike_dq", "time_to_strike", "family")}
            rows = np.flatnonzero(x["qualified"])
            if len(rows) < 64:
                raise ValueError("extra question bank is too small")
            cat = lambda t, v: torch.cat((t, torch.tensor(v[rows], **f32)))  # noqa: E731
            self.extra = torch.arange(len(self.q_pos), len(self.q_pos) + len(rows), device=dev)
            if self.timing_aim is not None:
                aims = []
                for f in files:
                    size = len(f["qualified"])
                    if cfg.landing_timing_direct_aim_xy:
                        aims.append(np.broadcast_to(cfg.landing_timing_direct_aim_xy, (size, 2)))
                    elif "intended_landing_xy" in f:
                        aims.append(f["intended_landing_xy"])
                    else:
                        aims.append(np.full((size, 2), np.nan))
                self.timing_aim = cat(self.timing_aim, np.concatenate(aims))
            self.q_pos, self.q_vel = cat(self.q_pos, x["target_position_offset"]), cat(self.q_vel, x["target_velocity"])
            self.q_vin, self.q_spin = cat(self.q_vin, x["incoming_velocity"]), cat(self.q_spin, x["incoming_spin"])
            pad = torch.zeros(len(rows), self.q_dq.shape[1], **f32)  # no clip adapter: these rows have a strike pose
            self.q_dq, self.q_ddq = torch.cat((self.q_dq, pad)), torch.cat((self.q_ddq, pad))
            has_load = all("strike_load" in f.files for f in files) and cfg.direct_action_gravity
            self.hold_load = torch.tensor(files[0]["hold_load"] if has_load else np.zeros(NJ), **f32)
            # A bank without poses (build_questions.py --no-poses, for ``extra_free``): one row of zeros stands for
            # all of them (two million rows of three (31,) tables are 0.7 GB on the device).
            self.extra_posed = bool(np.any(x["strike_q"][rows]))
            self.extra_ddq = None  # strike joint acceleration: see TaskCfg.extra_cruise_step
            if self.extra_posed and max(cfg.extra_cruise_s) > 0 and all("strike_ddq" in f.files for f in files):
                self.extra_ddq = torch.tensor(np.concatenate([f["strike_ddq"] for f in files])[rows], **f32)
            if self.extra_posed:
                self.extra_q, self.extra_dq = torch.tensor(x["strike_q"][rows], **f32), torch.tensor(x["strike_dq"][rows], **f32)
                load = np.concatenate([f["strike_load"] for f in files])[rows] if has_load else np.zeros_like(x["strike_q"][rows])
                self.extra_load = torch.tensor(load, **f32)
            else:
                self.extra_q, self.extra_dq = torch.zeros(1, NJ, **f32), torch.zeros(1, NJ, **f32)
                self.extra_load = self.hold_load[None].clone()
            self.extra_front = self._front_load(self.extra_q)
            self.direct_window = None
            if cfg.direct_window_adapter:
                from .stroke_window import CENTERS, direct_clock
                import hashlib
                with np.load(cfg.direct_window_adapter, allow_pickle=False) as fit:
                    hashes = [hashlib.sha256(Path(f.zip.filename).read_bytes()).hexdigest() for f in files]
                    if hashes != fit["bank_hashes"].tolist() or str(fit["clock"]) != direct_clock(cfg):
                        raise ValueError("direct window adapter does not match the source bank or clock")
                    ids, ticks, coeff = fit["ids"], fit["ticks"], fit["coeff"]
                    if (ids.ndim != 1 or ids.dtype.kind not in "iu" or not len(ids) or len(np.unique(ids)) != len(ids)
                            or np.any(ids < 0) or np.any(ids >= len(x["qualified"]))
                            or ticks.ndim != 1 or ticks.dtype.kind not in "iu" or not len(ticks)
                            or ticks.min() < 1 or ticks.max() > LAST_FRAME or len(np.unique(ticks)) != len(ticks)
                            or coeff.shape != (len(ids),len(ticks),len(CENTERS),len(self.stroke_joints)) or not np.isfinite(coeff).all()):
                        raise ValueError("invalid direct window adapter rows or timing")
                    lookup = np.zeros(len(x["qualified"]), dtype=np.int64)
                    lookup[ids] = np.arange(len(ids)) + 1
                    self.direct_window_rows = torch.tensor(lookup[rows], device=dev)
                    accepted = fit["accepted"]
                    if accepted.dtype != np.bool_ or accepted.shape != coeff.shape[:2]:
                        raise ValueError("invalid direct window acceptance table")
                    self.direct_window_accepted = torch.tensor(np.pad(accepted, ((1, 0), (0, 0))), device=dev)
                    self.direct_window_max_tick = int(ticks.max())
                    phases = np.full(self.direct_window_max_tick + 1, -1, dtype=np.int64)
                    phases[ticks] = np.arange(len(ticks))
                    self.direct_window_phases = torch.tensor(phases, device=dev)
                    self.direct_window_centers = torch.tensor(CENTERS, **f32)
                    self.direct_window = torch.tensor(np.concatenate([np.zeros((1,*coeff.shape[1:]), dtype=coeff.dtype),coeff]), **f32)
            # The Planner's lead is taken when it commits; the policy sees the target on its next 50 Hz tick.
            self.q_lead = torch.cat((self.q_lead, torch.tensor(
                np.maximum(np.floor(x["time_to_strike"][rows] / self.dt), 5) * self.dt, **f32)))
            self.q_family = torch.cat((self.q_family, torch.tensor(x["family"][rows].astype(np.int64), device=dev)))
            self.extra_steps = bool((x["family"][rows] >= 2).any())
            cross = np.concatenate([f["step_cross"] if "step_cross" in f.files else np.zeros(len(f["family"]), bool) for f in files])[rows]
            if cross.any() and not cfg.jam_bounds:
                raise ValueError("the extra bank has step_cross rows: set task.jam_bounds to their lateral range")
            self.q_cross = torch.cat((self.q_cross, torch.tensor(cross & (x["family"][rows] >= 2), device=dev)))
            far = np.concatenate([f["step_far"] if "step_far" in f.files else np.zeros(len(f["family"]), np.float32) for f in files])[rows]
            far = np.where((x["family"][rows] == 3) & ~cross, far, 0.0).clip(0.0, 1.0)
            if far.any() and self._far_legs is None:
                raise ValueError("the extra bank has step_far rows: set task.far_clip to the clip their poses were solved at")
            self.q_far = torch.cat((self.q_far, torch.tensor(far, **f32)))
            # rows kept without a strike pose (``pose_free``, jam_bank.py): asked like ``extra_free`` questions
            free = np.concatenate([f["pose_free"] if "pose_free" in f.files else np.zeros(len(f["family"]), bool) for f in files])[rows]
            self.q_free = torch.cat((self.q_free, torch.tensor(free, device=dev)))
            if cfg.extra_step_root_velocity and self.extra_posed and self.extra_steps:  # see TaskCfg.extra_step_root_velocity
                if cfg.extra_step_early[1] > 0:
                    raise ValueError("extra_step_root_velocity is for steps that are still moving at the strike: not with extra_step_early")
                self.extra_root_fit = FourStrokeTask._root_velocity_fit(
                    self, torch.tensor(x["family"][rows].astype(np.int64), device=dev), torch.tensor(cross, device=dev), torch.tensor(far, **f32))
                print("extra_step_root_velocity: " + ", ".join(f"{k} {v:.3f}" if isinstance(v, float) else f"{k} {v}" for k, v in self.extra_root_fit.items()), flush=True)
            if cfg.extra_balance > 0:  # rows of the extra bank sorted by (stroke, speed bin, height bin)
                fam = torch.tensor(x["family"][rows].astype(np.int64), device=dev)
                speed = torch.bucketize(torch.tensor(np.linalg.norm(x["incoming_velocity"][rows], axis=1), **f32),
                                        torch.tensor(cfg.extra_speed_edges, **f32), right=True)
                height = torch.bucketize(torch.tensor(x["target_position_offset"][rows][:, 2], **f32),
                                         torch.tensor(cfg.extra_height_edges, **f32), right=True)
                key = fam * 9 + speed * 3 + height
                count = torch.bincount(key, minlength=36)
                self.extra_sorted = self.extra[torch.argsort(key, stable=True)]
                self.extra_cell_len, self.extra_cell_start = count, torch.cumsum(count, 0) - count
                full = (count.view(4, 9) >= 16)  # a cell needs a few rows to be a kind of ball
                self.extra_cell_count = full.sum(1)
                # per stroke its populated cells first: (4, 9) cell numbers
                self.extra_cells = torch.argsort((~full).long(), dim=1, stable=True)
        # --- per-env timeline -------------------------------------------------------------
        z = lambda *shape, dtype=torch.float32: torch.zeros(*shape, dtype=dtype, device=dev)  # noqa: E731
        self.family, self.row = z(N, dtype=torch.long), z(N, dtype=torch.long)
        self.k, self.hold = z(N, dtype=torch.long), z(N, dtype=torch.long)
        self.wait = torch.full((N,), -1, dtype=torch.long, device=dev)  # ticks until the next ball; -1 = none scheduled
        self.ep_step = z(N, dtype=torch.long)
        self.since_stand = torch.full((N,), 10 ** 6, dtype=torch.long, device=dev)  # ticks since an entry from the stand
        self.hold_age = z(N, dtype=torch.long)  # ticks the reference has been in its hold (TaskCfg.hold_still_after_s)
        self.side_lock = torch.full((N,), -1, dtype=torch.long, device=dev)  # 0 forehand / 1 backhand episode, -1 mixed
        self.delay = z(N, dtype=torch.bool)
        self.arm_delay = z(N, dtype=torch.bool)  # this episode's arm commands act a tick late (arm_delay_probability)
        self.noise_scale = torch.ones(N, device=dev)  # this episode's share of the sensor noise (quiet_probability)
        self.arm_joints = torch.tensor([any(k in n for k in ("shoulder", "elbow", "wrist")) for n in a3.JOINTS], device=dev)
        self.short = z(N, dtype=torch.bool)  # the current question was announced late
        self.rush = z(N, dtype=torch.bool)  # ... less than the shortest preparation of any clip ahead
        self.jit_pos, self.jit_vel = z(N, 3), z(N, 3)  # per-question target displacement
        self.mocap_out = z(N, dtype=torch.long)  # ticks left of the current mocap dropout
        self.mocap_pose = z(N, 7)  # the base pose held during it
        self.mocap_pose[:, 3] = 1.0
        self.mocap_lag = z(N, dtype=torch.long)  # ticks by which this episode's mocap pose is late (mocap_delay_ticks)
        self.state_age = z(N)  # s by which this episode's gyro / joint state in the frame is old (state_age_s)
        self.mocap_ring = z(N, max(cfg.mocap_delay_ticks) + 1, 7)  # the last base poses, newest last
        self.mocap_ring[:, :, 3] = 1.0
        self.imu_tilt = z(N, dtype=torch.bool)  # this episode's roll / pitch come from the pelvis IMU (imu_tilt_probability)
        self.imu_drift = z(N, 3)  # the IMU's slow roll / pitch error of this tick, rad (imu_tilt_drift; yaw stays 0)
        self.direct = z(N, dtype=torch.bool)  # the current question's reference is a direct stroke (extra bank)
        self.cross = z(N, dtype=torch.bool)  # ... a step struck from the other side's step clip (TaskCfg.jam_bounds)
        self.far = z(N)  # ... its weight towards the turned step clip (TaskCfg.far_clip)
        self._row_free = bool(self.q_free.any())
        self.free = z(N, dtype=torch.bool)  # ... asked without a pose (``extra_free``)
        self.notice = torch.ones(N, **f32)  # ... announced this long before its strike
        # TaskCfg.prepare_probability: ticks left of the prepare phase before the clock runs, whether a stroke follows it,
        # the side it shows (0 forehand, 1 backhand) and how far the reference is into that side's ready pose
        self.prep, self.prep_fake = z(N, dtype=torch.long), z(N, dtype=torch.bool)
        self.prep_side, self.prep_level = z(N, dtype=torch.long), z(N)
        self._prepare = bool(cfg.prepare_probability > 0 and self.extra is not None and self.extra_posed)
        if self._prepare:
            share, back = cfg.prepare_pose
            fam = self.q_family[self.extra]
            usable = ~self.q_cross[self.extra] & ~self.q_free[self.extra]
            mid = lambda v, m: v[m].median(0).values  # noqa: E731
            sides = [(fam == side) & usable for side in (0, 1)]  # the stand strokes of each side
            self.prep_q = torch.stack([share * mid(self.extra_q, m) - back * mid(self.extra_dq, m) for m in sides])
            self.prep_load = torch.stack([share * (mid(self.extra_load, m) - self.hold_load) for m in sides])
            self.prep_pos = torch.stack([mid(self.q_pos[self.extra], m) for m in sides])
            self.prep_vel = torch.stack([mid(self.q_vel[self.extra], m) for m in sides])
        self._ready_share = z(N, NJ)  # share of the ready offset in the reference of this tick (for the gravity load)
        self._hold_joints = self.hold_ref[13:13 + NJ].clone()
        self.entry = torch.full((N,), -1, dtype=torch.long, device=dev)  # ticks into the entry handoff; -1 = none
        a, b, c = cfg.side_bounds  # lateral range per family: stand fh, stand bh, step fh, step bh
        self._side_lo = torch.tensor([a + 0.002, b + 0.002, -9.0, c + 0.002], **f32)
        self._side_hi = torch.tensor([b - 0.002, c - 0.002, a - 0.002, 9.0], **f32)
        if cfg.jam_bounds:
            self._side_lo[1] = cfg.jam_bounds[1] + 0.002
        kp_s, kd_s = stand_gains()
        self.stand_kp, self.stand_kd = torch.tensor(kp_s, **f32), torch.tensor(kd_s, **f32)
        self.policy_kp, self.policy_kd = torch.tensor(a3.KP, **f32), torch.tensor(getattr(sim, "message_kd", a3.KD), **f32)
        self.action_lead = cfg.direct_action_lead_s + (
            (self.policy_kd / self.policy_kp)[self.stroke_joints] if cfg.direct_action_joint_lag else 0.0)
        half = 0.5 * (math.log(sim.cfg.pd_scale[1]) - math.log(sim.cfg.pd_scale[0]))
        self._pd_log = (0.5 * (math.log(sim.cfg.pd_scale[1]) + math.log(sim.cfg.pd_scale[0])), half)
        self.mocap_bias, self.mocap_rpy, self.target_bias = z(N, 3), z(N, 3), z(N, 3)
        self.target_err, self.target_err_late, self.refine_at = z(N, 3), z(N, 3), z(N)  # (time, y, z) the actor is told wrong
        self.target_z = z(N, 3)  # the streamed error's unit process (TaskCfg.target_stream_s)
        # a strike that moves during the stroke (TaskCfg.retime_probability): the frame of the old clock at which it
        # moves (-1 = it does not, or it has), by how many ticks, and since then the shift (s) and the time to the new
        # strike at which it happened (the reference's phase lag decays from the one over the other)
        self.rt_at, self.rt_ticks = torch.full((N,), -1, dtype=torch.long, device=dev), z(N, dtype=torch.long)
        self.rt_amp, self.rt_from = z(N), z(N)
        self.mv_at, self.mv_delta = torch.full((N,), -1, dtype=torch.long, device=dev), z(N, 3)  # TaskCfg.target_move_probability
        self.mv_since = torch.full((N,), 10 ** 6, dtype=torch.long, device=dev)  # ticks since this stroke's target moved
        self.mv_shift = z(N, NJ)  # the reference strike pose's answer to that move (TaskCfg.target_move_follow_s)
        self.mv_done = z(N, 3)  # the move this stroke's target has made (taken back when the next question is drawn)
        self.mv_cum = z(N, 3)  # every move this environment's targets have made, never taken back (TaskCfg.target_move_history)
        self._target_error = torch.tensor(cfg.target_error, **f32)
        self._trace = None
        if cfg.target_trace:
            z_ = np.load(cfg.target_trace if Path(cfg.target_trace).is_absolute() else Path(__file__).resolve().parents[2] / cfg.target_trace)
            e = np.array(z_["error"], np.float32)  # (M, G, 3), NaN before each stroke's commit: filled with the commit's error
            for g in range(e.shape[1] - 2, -1, -1):
                gap = ~np.isfinite(e[:, g, 0])
                e[gap, g] = e[gap, g + 1]
            e = e[np.isfinite(e).all((1, 2))]
            self._trace = torch.tensor(e, **f32)
            self._trace_t0, self._trace_dt = float(z_["tts"][0]), float(z_["tts"][0] - z_["tts"][1])
            self.trace_row = torch.zeros(N, dtype=torch.long, device=self.device)
            self.trace_gain = z(N, 3)  # (1, +-1, 1) for a stroke with a trace, 0 for one with an exact command
        self._refine_error = torch.tensor(cfg.target_refine_error, **f32)
        self._yz = torch.tensor((0.0, 1.0, 1.0), **f32)
        self._tape = None
        self._idle_pos, self._idle_vel = torch.tensor(tuple(cfg.idle_pos), **f32), torch.tensor(IDLE_VEL, **f32)
        # Device constants: nothing may be copied from the host inside a captured update.
        self._mocap_noise = torch.tensor(cfg.mocap_noise, **f32)
        self._mocap_rpy_noise = torch.tensor(cfg.mocap_rpy_noise, **f32)
        self._imu_drift_sd = torch.tensor(tuple(cfg.imu_tilt_drift), **f32)
        # --- metrics ----------------------------------------------------------------------
        self._m = dict(strikes=z(4), pos=z(4), comp=z(4), vb=z(4), pos_err=z(4), vel_err=z(4), normal_err=z(4),
                       short_strikes=z(4), short_comp=z(4), rush_strikes=z(4), rush_comp=z(4), table=z(4),
                       return_err=z(4), return_ok=z(4), landing_err=z(4), landing_ok=z(4), face_rate=z(4),
                       falls=z(1), resets=z(1), torque=z(1), torque_stroke=z(1), stroke_ticks=z(1), beyond=z(1), terms={})
        if cfg.retime_probability > 0:  # per (earlier, unmoved, later): strikes, hits, racket along the velocity, landing, position
            self._m["retime"] = z(5, 3)
        self._stroke_table = z(N)  # deepest table penetration since the announcement
        self.max_step_reward = self.dt * (sum(TRACK_WEIGHTS.values()) + cfg.racket_position
                                          + cfg.racket_velocity + cfg.racket_normal + cfg.racket_drive
                                          + cfg.return_velocity + cfg.landing + cfg.racket_steady + cfg.racket_swing
                                          + cfg.feet_position + cfg.feet_height + cfg.root_height
                                          + cfg.trunk_upright + cfg.feet_flat + cfg.station + cfg.feet_station
                                          + cfg.heading + cfg.feet_heading
                                          + cfg.direct_arm + cfg.direct_face + cfg.direct_drive + cfg.direct_action
                                          + cfg.left_arm + cfg.feet_slip + cfg.stance_command + cfg.waist_rest
                                          + cfg.direct_waist_roll + cfg.racket_blade + cfg.hold_still + cfg.hold_upright)

    # ------------------------------------------------------------------ random helpers
    def _rand(self, *shape):
        return torch.rand(*shape, generator=self.gen, device=self.device)

    def _randn(self, *shape):
        return torch.randn(*shape, generator=self.gen, device=self.device)

    def _randint(self, lo, hi, n):
        return torch.randint(int(lo), int(hi) + 1, (n,), generator=self.gen, device=self.device)

    # ------------------------------------------------------------------ questions and clock
    def _new_question(self, ids):
        """Draw a bank row for ``ids`` and start its clock at the announcement frame."""
        cfg, n = self.cfg, len(ids)
        family = self._randint(0, 3, n)
        lock = self.side_lock[ids]
        if cfg.side_run_probability > 0:  # a one-sided episode keeps its side (families: even forehand, odd backhand)
            family = torch.where(lock >= 0, (family // 2) * 2 + lock.clamp(min=0), family)
        row = torch.zeros(n, dtype=torch.long, device=self.device)
        use_plane = self._rand(n) < cfg.plane_probability
        u = self._rand(n)
        # Drawn only when enabled, so the question stream of earlier evaluations is unchanged.
        use_low = self._rand(n) < cfg.low_probability if cfg.low_probability > 0 else torch.zeros_like(use_plane)
        use_high = (self._rand(n) < cfg.high_probability) & ~use_low if cfg.high_probability > 0 else torch.zeros_like(use_plane)
        special = use_low | use_high
        reach = torch.zeros(n, device=self.device)  # lateral displacement of an edge question
        if cfg.edge_probability > 0:  # drawn only when enabled
            use_edge = (self._rand(n) < cfg.edge_probability) & ~special
            outer = self._rand(n) < 0.5  # the family's upper (left) edge, else its lower (right) one
            if cfg.edge_split_only:
                use_edge = use_edge & (family <= 1)
                outer = family == 0  # stand forehand moves left over the split, stand backhand right
            reach = torch.where(use_edge, self._rand(n) * cfg.edge_overreach * torch.where(outer, 1.0, -1.0), reach)
            special = special | use_edge
        for f in range(4):
            mask = family == f
            for pool, pick in ((self.planes[f], mask & use_plane & ~special), (self.pools[f], mask & ~use_plane & ~special),
                               (self.lows[f], mask & use_low), (self.highs[f], mask & use_high)):
                row = torch.where(pick, pool[(u * len(pool)).long().clamp(max=len(pool) - 1)], row)
            if cfg.edge_probability > 0:
                for pool, pick in ((self.edges[f][0], mask & use_edge & ~outer), (self.edges[f][1], mask & use_edge & outer)):
                    row = torch.where(pick, pool[(u * len(pool)).long().clamp(max=len(pool) - 1)], row)
        extra = torch.zeros_like(use_plane)
        if self.extra is not None:  # drawn only when enabled
            extra = self._rand(n) < cfg.extra_probability
            pick = self.extra[(self._rand(n) * len(self.extra)).long().clamp(max=len(self.extra) - 1)]
            if cfg.extra_balance > 0:  # drawn only when enabled
                f = self.q_family[pick]
                cells = self.extra_cell_count[f]
                j = (self._rand(n) * cells).long().clamp(max=8)
                cell = f * 9 + self.extra_cells[f, j]
                size = self.extra_cell_len[cell]
                inside = (self._rand(n) * size).long().clamp(max=len(self.extra_sorted) - 1)
                even = self.extra_sorted[(self.extra_cell_start[cell] + inside).clamp(max=len(self.extra_sorted) - 1)]
                pick = torch.where((self._rand(n) < cfg.extra_balance) & (cells > 0) & (size > 0), even, pick)
            if cfg.side_run_probability > 0:  # a bank row of the other side: the clip question of the kept side instead
                extra = extra & ((lock < 0) | (self.q_family[pick] % 2 == lock))
            row = torch.where(extra, pick, row)
            if cfg.extra_free > 0:  # drawn only when enabled
                self.free[ids] = extra & (self._rand(n) < cfg.extra_free)
            family = torch.where(extra, self.q_family[row], family)
            reach = torch.where(extra, torch.zeros_like(reach), reach)
            use_low, use_plane = use_low & ~extra, use_plane | extra  # no plane move: they are on the deploy plane
        self.family[ids], self.row[ids] = family, row
        self.cross[ids] = extra & self.q_cross[row]
        self.far[ids] = torch.where(extra, self.q_far[row], torch.zeros_like(self.q_far[row]))
        if self._row_free:  # no draw: the question stream of other banks is unchanged
            self.free[ids] = self.free[ids] | (extra & self.q_free[row]) if cfg.extra_free > 0 else extra & self.q_free[row]
        lead = self.q_lead[row]
        if self.extra is not None and cfg.extra_notice_stretch[0] > 0:  # drawn only when enabled
            early = extra & (self._rand(n) < cfg.extra_notice_stretch[0])
            more = torch.round(self._rand(n) * cfg.extra_notice_stretch[1] / self.dt) * self.dt
            lead = torch.where(early, lead + more, lead)
        if self.extra is not None and cfg.extra_notice_floor[0] > 0:  # drawn only when enabled
            share, lo, hi = cfg.extra_notice_floor
            floor = torch.round((lo + self._rand(n) * (hi - lo)) / self.dt) * self.dt
            lead = torch.where(extra & (self._rand(n) < share) & (lead < floor), floor, lead)
        if self.extra is not None and cfg.extra_notice_late[0] > 0:  # drawn only when enabled
            share, lo, hi = cfg.extra_notice_late
            late = torch.round((lo + self._rand(n) * (hi - lo)) / self.dt) * self.dt
            lead = torch.where(extra & (family < 2) & (self._rand(n) < share) & (late < lead), late, lead)
        short = torch.zeros(n, dtype=torch.bool, device=self.device)
        if self.short_any:  # no draws otherwise: the question stream of earlier evaluations is unchanged
            low = cfg.short_notice_min_s
            late = torch.ceil((low + self._rand(n) * (self.T[family] - low).clamp_min(0.0)) / self.dt - 1e-4) * self.dt
            short = (self._rand(n) < self.short_p[family]) & (late < lead - 1e-6) & ~extra
            lead = torch.where(short, late, lead)
        rush = torch.zeros(n, dtype=torch.bool, device=self.device)
        if cfg.rush_probability > 0:  # drawn only when enabled
            a, b = cfg.rush_notice_s
            late = torch.ceil((a + self._rand(n) * (b - a)) / self.dt - 1e-4) * self.dt
            rush = (self._rand(n) < cfg.rush_probability) & (late < lead - 1e-6) & ~extra
            lead = torch.where(rush, late, lead)
        self.direct[ids], self.notice[ids] = extra, lead
        self.short[ids] = short & ~rush & ~extra
        self.rush[ids] = rush | extra  # scored together: questions announced less than any clip's preparation ahead
        if cfg.target_move_probability > 0:
            # a move belongs to its own stroke: without target jitter (evaluate.py's default) nothing else resets the
            # displacement, and the moves of a run added up to a random walk of the targets (8 cm on average: the
            # "one move" evaluations of 2026-12-01 morning; training has the jitter and was not affected)
            self.jit_pos[ids] = self.jit_pos[ids] - self.mv_done[ids]
            self.mv_done[ids] = 0.0
        if cfg.target_jitter_pos > 0 or cfg.target_jitter_vel > 0:  # drawn only when enabled
            self.jit_pos[ids] = (self._rand(n, 3) * 2 - 1) * cfg.target_jitter_pos
            self.jit_vel[ids] = (self._rand(n, 3) * 2 - 1) * cfg.target_jitter_vel
        elif cfg.edge_probability > 0:
            self.jit_pos[ids] = 0.0
        if cfg.edge_probability > 0:
            self.jit_pos[ids, 1] += reach
        if cfg.low_on_plane > 0 and cfg.low_probability > 0:  # drawn only when enabled
            move = use_low & (self._rand(n) < cfg.low_on_plane)
            x = cfg.plane_x[0] + self._rand(n) * (cfg.plane_x[1] - cfg.plane_x[0])
            self.jit_pos[ids, 0] = torch.where(move, x - self.q_pos[row, 0], self.jit_pos[ids, 0])
        if cfg.plane_shift > 0:  # drawn only when enabled
            move = ~use_plane & ~use_low & (self._rand(n) < cfg.plane_shift)
            x = cfg.plane_x[0] + self._rand(n) * (cfg.plane_x[1] - cfg.plane_x[0])
            self.jit_pos[ids, 0] = torch.where(move, x - self.q_pos[row, 0], self.jit_pos[ids, 0])
        if cfg.side_consistent:
            # The policy is not told which stroke is meant: it can only read it from where the ball is.
            # A displaced target must therefore stay on its own stroke's side of the lateral boundaries,
            # or the same position is asked as a forehand and as a backhand and the policy learns a blend.
            y = self.q_pos[row, 1] + self.jit_pos[ids, 1]
            lo, hi = self._side_lo[family], self._side_hi[family]
            if cfg.jam_bounds:  # a step to the right for the balls at the shoulder stays in its own range
                jam = extra & self.q_cross[row]
                lo = torch.where(jam, cfg.jam_bounds[0] + 0.002, lo)
                hi = torch.where(jam, cfg.jam_bounds[1] - 0.002, hi)
            if self.extra is not None and not self.extra_steps:  # all stand strokes over the whole side: only the split binds
                split = cfg.side_bounds[1]
                lo = torch.where(extra, torch.where(family % 2 == 0, -9.0, split + 0.002), lo)
                hi = torch.where(extra, torch.where(family % 2 == 0, split - 0.002, 9.0), hi)
            self.jit_pos[ids, 1] += (y.clamp(lo, hi) - y)
        if cfg.target_move_probability > 0:  # drawn only when enabled
            a, b = cfg.target_move_tts
            at = torch.round((a + self._rand(n) * (b - a)) / self.dt)  # ticks before the strike
            on = (self._rand(n) < cfg.target_move_probability) & (at >= 1) & (at <= torch.round(lead / self.dt) - 1)
            d = self._randn(n, 2).clamp(-2.0, 2.0) * torch.tensor(cfg.target_move_std, device=self.device)
            if cfg.side_consistent:  # the moved target stays on its stroke's side
                y = self.q_pos[row, 1] + self.jit_pos[ids, 1]
                d[:, 0] = (y + d[:, 0]).clamp(lo - cfg.target_move_cross, hi + cfg.target_move_cross) - y
            self.mv_at[ids] = torch.where(on, STRIKE_FRAME - at.long(), torch.full_like(self.k[ids], -1))
            self.mv_delta[ids] = 0.0
            self.mv_delta[ids, 1:] = d
            self.mv_since[ids] = 10 ** 6
            self.mv_shift[ids] = 0.0
        self._stroke_table[ids] = 0.0
        self.k[ids] = STRIKE_FRAME - torch.round(lead / self.dt).long()
        self.wait[ids] = -1
        if getattr(self, "_prepare", False):  # drawn only when enabled
            lo, hi = cfg.prepare_s
            ticks = torch.round((lo + self._rand(n) * (hi - lo)) / self.dt).long()
            on = extra & (self._rand(n) < cfg.prepare_probability)
            wrong = self._rand(n) < cfg.prepare_wrong
            side = torch.where(wrong, 1 - family % 2, family % 2)
            # a ready pose still fading (after a prepare without a stroke) keeps its side: the reference does not jump
            self.prep_side[ids] = torch.where(self.prep_level[ids] > 0, self.prep_side[ids], side)
            self.prep[ids] = torch.where(on, ticks, torch.zeros_like(ticks))
            self.prep_fake[ids] = False
        self.target_bias[ids] = self._randn(n, 3) * cfg.target_bias
        if self._trace is not None:  # drawn only when enabled
            self.trace_row[ids] = (self._rand(n) * len(self._trace)).long().clamp(max=len(self._trace) - 1)
            on = (self._rand(n) < cfg.target_trace_probability).float()
            side = torch.where(self._rand(n) < 0.5, -1.0, 1.0)
            self.trace_gain[ids] = torch.stack((on, on * side, on), -1)
        if max(cfg.target_error) > 0 and cfg.target_stream_s > 0:  # drawn only when enabled
            self.target_z[ids] = self._randn(n, 3)
        elif max(cfg.target_error) > 0:  # drawn only when enabled
            horizon = 0.3 + 0.7 * lead.clamp(max=0.6) / 0.40
            self.target_err[ids] = self._randn(n, 3) * self._target_error * horizon[:, None]
            lo, hi = cfg.target_refine_tts
            self.refine_at[ids] = lo + self._rand(n) * (hi - lo)
            self.target_err_late[ids] = self._randn(n, 3) * self._refine_error
        if cfg.retime_probability > 0:  # drawn only when enabled
            lo, hi = cfg.retime_tts
            new = torch.round((lo + self._rand(n) * (hi - lo)) / self.dt)  # ticks to the new strike when it moves
            most = round(cfg.retime_max_s / self.dt)
            ticks = torch.round(self._randn(n) * cfg.retime_shift_s / self.dt).clamp(-most, most)
            cap = torch.floor((cfg.retime_rate - 1) / 1.5 * (new - cfg.retime_settle_s / self.dt) + 1e-4).clamp_min(0.0)
            ticks = torch.minimum(torch.maximum(ticks, -cap), cap)
            old = new - ticks  # ticks to the old strike on that tick: after the announcement, before the strike
            on = (self._rand(n) < cfg.retime_probability) & (ticks != 0) & (old >= 1) & (old <= torch.round(lead / self.dt) - 1)
            self.rt_at[ids] = torch.where(on, STRIKE_FRAME - old.long(), torch.full_like(self.k[ids], -1))
            self.rt_ticks[ids] = torch.where(on, ticks.long(), torch.zeros_like(self.k[ids]))
            self.rt_amp[ids], self.rt_from[ids] = 0.0, 0.0

    def advance(self):
        """One control tick of the exogenous rally clock."""
        cfg = self.cfg
        held = self.hold > 0
        self.hold = (self.hold - 1).clamp(min=0)
        prepping = ~held & (self.prep > 0)  # the clock stands while a side is prepared (TaskCfg.prepare_probability)
        self.prep = torch.where(prepping, self.prep - 1, self.prep)
        self.k = self.k + (~held & ~prepping).long()
        self.ep_step += 1
        self.since_stand += 1
        self.entry = torch.where(self.entry >= 0, self.entry + 1, self.entry)
        self.entry = torch.where(self.entry.float() * self.dt >= cfg.entry_handoff_s, torch.full_like(self.entry, -1), self.entry)
        # From +0.5 s after the strike the next ball is scheduled once.
        schedule = (self.k >= NEXT_BALL_FRAME) & (self.wait < 0) & ~held & ~prepping
        n = int(self.N)
        arrival = self._randint(*cfg.next_ball_steps, n)
        arrival = torch.where(self._rand(n) < cfg.immediate_probability, torch.zeros_like(arrival), arrival)
        arrival = torch.where(self._rand(n) < cfg.dwell_probability, self._randint(*cfg.dwell_steps, n), arrival)
        self.wait = torch.where(schedule, arrival, self.wait)
        arrived = (self.wait == 0) & ~held
        self.wait = torch.where(self.wait > 0, self.wait - 1, self.wait)
        self.k = self.k.clamp(max=LAST_FRAME)
        ids = arrived.nonzero().flatten()
        if len(ids) and self._prepare and cfg.prepare_false > 0:  # drawn only when enabled: a prepare that no stroke follows
            # from the hold only: the reference of a recovery under way would have nowhere to go back to
            fake = (self._rand(len(ids)) < cfg.prepare_probability * cfg.prepare_false) & (self.k[ids] >= LAST_FRAME)
            lo, hi = cfg.prepare_s
            ticks = torch.round((lo + self._rand(len(ids)) * (hi - lo)) / self.dt).long().clamp(min=1)
            side = (self._rand(len(ids)) < 0.5).long()
            none = ids[fake]
            self.prep[none], self.prep_fake[none], self.wait[none] = ticks[fake], True, -1  # the next ball is scheduled after it
            self.prep_side[none] = torch.where(self.prep_level[none] > 0, self.prep_side[none], side[fake])
            ids = ids[~fake]
        if len(ids):
            self._new_question(ids)
        holding = (self.hold > 0) | (self.k >= LAST_FRAME)
        if self._prepare:  # the ready pose comes in while a side is prepared, goes out in a hold, stays through the approach
            prepping = (self.hold == 0) & (self.prep > 0)
            step = self.dt / cfg.prepare_blend_s
            level = torch.where(prepping, self.prep_level + step, torch.where(holding, self.prep_level - step, self.prep_level))
            struck = ~prepping & ~holding & (self.k >= STRIKE_FRAME)
            self.prep_level = torch.where(struck, torch.zeros_like(level), level.clamp(0.0, 1.0))
            holding = holding & ~prepping & (self.prep_level <= 0)
        self.hold_age = torch.where(holding, self.hold_age + 1, torch.zeros_like(self.hold_age))
        if cfg.retime_probability > 0:  # the strike moves: the clock jumps, the reference's phase does not (_reference)
            move = (self.k == self.rt_at) & ~held & (self.rt_at >= 0)
            self.k = torch.where(move, self.k - self.rt_ticks, self.k)
            self.rt_amp = torch.where(move, self.rt_ticks.float() * self.dt, self.rt_amp)
            self.rt_from = torch.where(move, (STRIKE_FRAME - self.k).float() * self.dt, self.rt_from)
            self.rt_at = torch.where(move, torch.full_like(self.rt_at, -1), self.rt_at)
        if cfg.target_move_probability > 0:  # the true target moves: everything that reads it follows from this tick on
            move = (self.k == self.mv_at) & ~held & (self.mv_at >= 0)
            self.jit_pos = self.jit_pos + torch.where(move[:, None], self.mv_delta, torch.zeros_like(self.mv_delta))
            self.mv_done = self.mv_done + torch.where(move[:, None], self.mv_delta, torch.zeros_like(self.mv_delta))
            self.mv_cum = self.mv_cum + torch.where(move[:, None], self.mv_delta, torch.zeros_like(self.mv_delta))
            self.mv_at = torch.where(move, torch.full_like(self.mv_at, -1), self.mv_at)
            self.mv_since = torch.where(move, torch.zeros_like(self.mv_since), (self.mv_since + 1).clamp_max(10 ** 6))
            if cfg.target_move_follow_s > 0 and self.extra is not None:  # the reference follows (direct strokes with a pose)
                moved = (move & self.direct & ~self.free).nonzero().flatten()
                if len(moved):
                    self.mv_shift[moved] = self._move_shift(moved)
        if max(cfg.target_error) > 0 and cfg.target_stream_s > 0:  # drawn only when enabled
            keep = math.exp(-self.dt / cfg.target_stream_s)
            self.target_z = keep * self.target_z + math.sqrt(1 - keep * keep) * self._randn(n, 3)
        if cfg.mocap_delay_ticks[1] > 0:
            self.mocap_ring = torch.cat((self.mocap_ring[:, 1:], self.sim.state()[:, None, :7]), 1)
        if cfg.imu_tilt_probability > 0 and max(cfg.imu_tilt_drift) > 0:  # drawn only when enabled
            keep = math.exp(-self.dt / cfg.imu_tilt_drift_s)
            walk = keep * self.imu_drift[:, :2] + math.sqrt(1 - keep * keep) * self._randn(n, 2) * self._imu_drift_sd
            self.imu_drift = torch.cat((walk, torch.zeros_like(walk[:, :1])), -1)
        if cfg.mocap_dropout_rate > 0:  # drawn only when enabled
            a, b = cfg.mocap_dropout_s
            start = (self.mocap_out == 0) & (self._rand(n) < cfg.mocap_dropout_rate * self.dt)
            ticks = torch.round((a + self._rand(n) * (b - a)) / self.dt).long().clamp(min=1)
            self.mocap_pose = torch.where(start[:, None], self.sim.state()[:, :7], self.mocap_pose)
            self.mocap_out = torch.where(start, ticks, (self.mocap_out - 1).clamp(min=0))
        self._tape = None

    def _reference(self):
        """Reference state (N, 75) and public clock for the current timeline."""
        f, k = self.family, self.k
        T, L = self.T[f], self.L[f]
        step = None
        if self.extra is not None and self.extra_steps:  # a direct step: the clip's preparation fits the notice
            step = self.direct & (f >= 2)
            T = torch.where(step, self.notice.clamp_min(self.dt), T)
            lead = torch.full_like(T, self.cfg.extra_step_lead_s)
            if self.cfg.jam_step_lead_s > 0 and getattr(self, "cross", None) is not None and getattr(self, "_jam_legs", None) is not None:
                lead = torch.where(self.cross, torch.full_like(T, self.cfg.jam_step_lead_s), lead)
            L = torch.where(step, torch.maximum(T, lead), L)
        true = (STRIKE_FRAME - k).float() * self.dt  # the clock: time to the strike
        r, pace = true, None  # the reference's phase, and how fast it runs against the clock
        if self.cfg.retime_probability > 0:  # the strike moved during this stroke: the phase closes the gap smoothly
            settle = self.cfg.retime_settle_s
            span = (self.rt_from - settle).clamp_min(self.dt)
            x = ((true - settle) / span).clamp(0.0, 1.0)
            r = true - self.rt_amp * x * x * (3 - 2 * x)
            pace = 1 - self.rt_amp * 6 * x * (1 - x) / span
        rs, Ts, Ls, planted = r, T, L, None  # the clip's phase: a step announced early runs ahead of the stroke (extra_step_early)
        if step is not None and self.cfg.extra_step_early[1] > 0:
            lo, most = self.cfg.extra_step_early
            ahead = torch.where(step, (self.notice - lo).clamp(0.0, most), torch.zeros_like(T))
            Ts = (T - ahead).clamp_min(self.dt)
            Ls = torch.where(step, torch.maximum(Ts, lead), L)
            rs = r - ahead
            planted = (r > 0) & (rs <= 0)  # the step is done: the clip's strike frame until the strike
        u = (rs / Ts).clamp(0.0, 1.0)
        smooth = u * u * (3 - 2 * u)
        src = rs + (Ls - Ts) * smooth
        if planted is not None:
            src = torch.where(planted, torch.zeros_like(src), src)
        pre_frame = torch.round(STRIKE_FRAME - src / self.dt).long().clamp(min=0)
        rate = torch.where(rs > 0, 1 + (Ls - Ts) / Ts * 6 * u * (1 - u), torch.ones_like(r))
        if planted is not None:
            rate = torch.where(planted, torch.zeros_like(rate), rate)
        frame = torch.where(r > 0, pre_frame, k)
        startup = self.hold > 0
        in_hold = startup | (k >= LAST_FRAME)
        cross = getattr(self, "cross", None)  # whose clip gives root, legs and left arm (TaskCfg.jam_bounds)
        other = 5 - f if getattr(self, "_jam_legs", None) is None else torch.full_like(f, self._jam_legs)
        legs = f if cross is None else torch.where(cross & (f >= 2), other, f)
        ref = self.clip[legs, frame].clone()
        clip_window = getattr(self, "window_coeff", None) is not None
        direct_window = getattr(self, "direct_window", None) is not None
        fit_clip = getattr(self, "_fit_window", False)
        fit_direct = getattr(self, "_fit_direct_window", False)
        if clip_window or direct_window or fit_clip or fit_direct:
            # Time-warping rounded frames causes duplicated/skipped poses, especially on steps.
            # Interpolate the source sample before superposing the C2 correction.
            phase = (STRIKE_FRAME - src / self.dt).clamp(0, LAST_FRAME)
            left = phase.long()
            w = (phase - left)[:, None]
            first = self.clip[legs, left]
            last = self.clip[legs, (left + 1).clamp_max(LAST_FRAME)]
            interp = torch.lerp(first, last, w)
            quat = last[:, 3:7]
            quat = torch.where((quat * first[:, 3:7]).sum(-1, keepdim=True) < 0, -quat, quat)
            interp[:, 3:7] = torch.nn.functional.normalize(torch.lerp(first[:, 3:7], quat, w), dim=-1)
            use = torch.full_like(r, fit_clip, dtype=torch.bool)
            if clip_window:
                use |= (self.row < self.bank_rows) & (self.window_index[self.row.clamp_max(self.bank_rows - 1)] != 0)
            if direct_window:
                ix, _, fitted = self._direct_window_rows(self._extra_row(self.row))
                use |= self.direct & fitted & (ix != 0) & ~self.free
            if fit_direct:
                use |= self.direct
            ref = torch.where((use & (r > 0))[:, None], interp, ref)
        if getattr(self, "_far_legs", None) is not None:  # the far step backhand: root and legs towards the turned clip
            mine = self.direct & (f == 3) if cross is None else self.direct & (f == 3) & ~cross
            ref = FourStrokeTask._far_blend(self, ref, frame, self.far * mine)
        ref[:, 7:13] *= rate[:, None]
        ref[:, 13 + NJ:] *= rate[:, None]
        tts = torch.where(startup, torch.full_like(r, IDLE_TTS), true)
        a, b, da, db = _envelope(-torch.where(startup, tts, r), T)
        row = self.row
        arm_q = 13 + self.arm
        arm_qd = 13 + NJ + self.arm
        ref[:, arm_q] += a[:, None] * self.q_dq[row] + b[:, None] * self.q_ddq[row]
        ref[:, arm_qd] += da[:, None] * self.q_dq[row] + db[:, None] * self.q_ddq[row]
        if getattr(self, "window_coeff", None) is not None:
            from .stroke_window import basis
            coeff = self.window_coeff[self.window_index[row.clamp_max(self.bank_rows - 1)]]
            bq, bv, _ = basis(-r, self.window_centers, torch.clamp_min)
            joints = self.window_joints
            ref[:, 13 + joints] += (bq[:, None] @ coeff).squeeze(1)
            ref[:, 13 + NJ + joints] += (bv[:, None] @ coeff).squeeze(1)
        if self.extra is not None:
            direct = self._direct(row, r)
            if step is not None:  # root, legs and left arm of the step clip under the direct waist and right arm
                direct = torch.where((step[:, None] & ~self._stroke_cols[None]), ref, direct)
            ref = torch.where(self.direct[:, None], direct, ref)
        if pace is not None:  # every rate above is per second of phase
            ref[:, 7:13] *= pace[:, None]
            ref[:, 13 + NJ:] *= pace[:, None]
        ref = torch.where(in_hold[:, None], self.hold_ref[None], ref)
        if getattr(self, "_prepare", False):  # a side is prepared, or its ready pose goes back to HOLD
            prepping = ~startup & (self.prep > 0)
            lvl = self.prep_level
            ready = prepping | (~startup & (k >= LAST_FRAME) & (lvl > 0))
            offset = self.prep_q[self.prep_side]
            pose = self.hold_ref[None].repeat(len(lvl), 1)
            pose[:, 13:13 + NJ] += (lvl * lvl * (3 - 2 * lvl))[:, None] * offset
            going = torch.where(prepping & (lvl < 1), 1.0, torch.where(prepping, 0.0, -1.0))
            pose[:, 13 + NJ:] = (going * 6 * lvl * (1 - lvl) / self.cfg.prepare_blend_s)[:, None] * offset
            ref = torch.where(ready[:, None], pose, ref)
            in_hold = in_hold & ~ready
            tts = torch.where(prepping, torch.full_like(tts, PREP_TTS), tts)
            share = (lvl * lvl * (3 - 2 * lvl))[:, None].expand(-1, NJ)
            self._ready_share = torch.where(ready[:, None], share, self._ready_share if self.extra is not None else torch.zeros_like(share))
        return ref, tts, in_hold, startup

    def _far_blend(self, ref, frame, weight):
        """``ref`` (n, 75) with the rows of ``weight`` (n,) > 0 replaced by the step backhand clip carried that share
        of the way through ``far_clip``'s levels at ``frame`` (n,): neighbouring levels blended (level 0 is the step
        backhand clip itself), the root's quaternion normalised. The levels differ in root and legs only."""
        levels = self._far_levels
        x = (weight * levels).clamp(0.0, float(levels))
        i = x.floor().clamp(max=levels - 1).long()
        t = (x - i)[:, None]
        a = self.clip[torch.where(i == 0, torch.full_like(i, 3), self._far_legs + i - 1), frame]
        out = a + t * (self.clip[self._far_legs + i, frame] - a)
        out[:, 3:7] = out[:, 3:7] / out[:, 3:7].norm(dim=-1, keepdim=True)
        return torch.where((weight > 0)[:, None], out, ref)

    def _root_velocity_fit(self, family, cross, far):
        """TaskCfg.extra_step_root_velocity: ``extra_dq`` of the step rows (``family`` >= 2; per pose-table row with ``cross``
        and ``far`` as the questions carry them) re-solved in place, so that with the pelvis moving as their step clip's
        does at the strike frame the racket's velocity and its face's turning rate are what the bank's rates give with
        the pelvis at rest. Least travel under ``TaskCfg.target_move_follow_weights`` from the racket's numeric Jacobian
        over waist and right arm at the reference's strike state (as ``_move_shift``). Returns what it did (a dict)."""
        cfg, joints = self.cfg, self.stroke_joints
        dev, dt = self.extra_dq.device, self.extra_dq.dtype
        weights = torch.tensor(cfg.target_move_follow_weights, device=dev, dtype=dt)
        m, eps, face = len(joints), 1e-3, 0.3  # a radian of face turn weighs as 0.3 m
        damp = 1e-4 * torch.eye(6, device=dev, dtype=dt)  # the face rows have rank two
        todo = torch.nonzero(family >= 2).flatten()
        before, after, size = [], [], []
        for part in todo.split(2048):
            n, f = len(part), family[part]
            legs = torch.where(cross[part], 5 - f if self._jam_legs is None else torch.full_like(f, self._jam_legs), f)
            clip = self.clip[legs, STRIKE_FRAME]
            if self._far_legs is not None:
                clip = FourStrokeTask._far_blend(self, clip, torch.full_like(f, STRIKE_FRAME), far[part] * (f == 3))
            pose = self.hold_ref[None].repeat(n, 1)
            pose[:, 13:13 + NJ] += self.extra_q[part]
            base = torch.where(self._stroke_cols[None], pose, clip)
            base[:, 13 + NJ:] = 0.0
            carried = base.clone()  # the pelvis moving, every joint still: what the step alone gives the racket
            base[:, 7:13] = 0.0
            states = base[None].repeat(m + 1, 1, 1)
            for c, j in enumerate(joints.tolist()):
                states[c + 1, :, 13 + j] += eps
            sign = torch.where(f % 2 == 0, 1.0, -1.0).to(dt)
            with torch.no_grad():
                pos, _, normal = self.racket(self.kin(states.flatten(0, 1)), sign.repeat(m + 1))
                bodies = self.kin(carried)
                _, v_root, n0 = self.racket(bodies, sign)
                turn = torch.cross(bodies[2][:, self.wrist], n0, dim=-1)
            pos, normal = pos.view(m + 1, n, 3), normal.view(m + 1, n, 3)
            J = torch.cat((pos[1:] - pos[:1], face * (normal[1:] - normal[:1])), -1).permute(1, 2, 0) / eps  # (n, 6, joints)
            JW = J * weights
            want = -torch.cat((v_root, face * turn), -1)
            d = (JW.transpose(1, 2) @ torch.linalg.solve(J @ JW.transpose(1, 2) + damp, want[:, :, None]))[..., 0]
            d = d.clamp(-3.0, 3.0)
            self.extra_dq[part[:, None], joints[None]] += d
            left = (J @ d[:, :, None])[..., 0] - want
            before.append(v_root.norm(dim=-1))
            after.append(left[:, :3].norm(dim=-1))
            size.append(d.abs().max(dim=-1).values)
        if not before:
            return dict(rows=0)
        before, after, size = torch.cat(before), torch.cat(after), torch.cat(size)
        return dict(rows=len(todo), racket_velocity_from_the_step_mps=float(before.median()), left_mps=float(after.median()),
                    left_max_mps=float(after.max()), largest_joint_rate_change_median=float(size.median()), largest_joint_rate_change_max=float(size.max()))

    def _move_shift(self, ids):
        """Joint offsets (n, NJ) that carry the racket of the strike pose of worlds ``ids`` by their target's move
        (``mv_delta``) with the face unturned: least travel under ``TaskCfg.target_move_follow_weights``, from the
        racket's numeric Jacobian over waist and right arm at the reference's strike state."""
        cfg, joints, n = self.cfg, self.stroke_joints, len(ids)
        family = self.family[ids]
        base = self.hold_ref[None].repeat(n, 1)
        base[:, 13:13 + NJ] += self.extra_q[FourStrokeTask._extra_row(self, self.row[ids])]
        if self.extra_steps:  # a direct step strikes from the step clip's strike frame
            legs = torch.where(self.cross[ids] & (family >= 2), 5 - family if self._jam_legs is None else torch.full_like(family, self._jam_legs), family)
            base = torch.where((family >= 2)[:, None] & ~self._stroke_cols[None], self.clip[legs, STRIKE_FRAME], base)
            if self._far_legs is not None:
                far = FourStrokeTask._far_blend(self, base, torch.full_like(family, STRIKE_FRAME), self.far[ids] * (family == 3))
                base = torch.where(~self._stroke_cols[None], far, base)
        base[:, 7:13], base[:, 13 + NJ:] = 0.0, 0.0
        m, eps, face = len(joints), 1e-3, 0.3  # a radian of face turn weighs as 0.3 m
        states = base[None].repeat(m + 1, 1, 1)
        for c, j in enumerate(joints.tolist()):
            states[c + 1, :, 13 + j] += eps
        sign = torch.where(family % 2 == 0, 1.0, -1.0)
        with torch.no_grad():
            pos, _, normal = self.racket(self.kin(states.flatten(0, 1)), sign.repeat(m + 1))
        pos, normal = pos.view(m + 1, n, 3), normal.view(m + 1, n, 3)
        J = torch.cat((pos[1:] - pos[:1], face * (normal[1:] - normal[:1])), -1).permute(1, 2, 0) / eps  # (n, 6, joints)
        JW = J * torch.tensor(cfg.target_move_follow_weights, device=J.device, dtype=J.dtype)
        want = torch.cat((self.mv_delta[ids], torch.zeros(n, 3, device=J.device)), -1)
        damp = 1e-4 * torch.eye(6, device=J.device)  # the face rows have rank two
        dq = (JW.transpose(1, 2) @ torch.linalg.solve(J @ JW.transpose(1, 2) + damp, want[:, :, None]))[..., 0]
        shift = torch.zeros(n, NJ, device=J.device)
        shift[:, joints] = dq.clamp(-0.3, 0.3)
        return shift

    def _load(self):
        """Gravity's command offset of the stroke joints for the current reference of a direct stroke (N, 10)."""
        joints = self.stroke_joints
        if self.extra is None or not hasattr(self, "_blend"):
            return torch.zeros(self.N, len(joints), device=self.device)
        i = self._extra_row(self.row)
        hold = self.hold_load[joints]
        load = hold + self._blend[:, joints] * (self.extra_load[i][:, joints] - hold)
        if getattr(self, "_prepare", False):  # the ready pose's share of its side's load
            load = load + self._ready_share[:, joints] * self.prep_load[self.prep_side][:, joints]
        return load * self.direct[:, None].float()

    def _extra_row(self, row):
        """Index of bank row ``row`` in the extra bank's pose tables (row 0 for a bank without poses)."""
        i = (row - self.extra[0]).clamp(min=0)
        return i if getattr(self, "extra_posed", True) else torch.zeros_like(i)

    def _smooth(self, tts, in_hold):
        """Weight of each joint's action in the smoothness terms this tick (N, NJ): 1, less for a joint going
        ahead of the cubic before the strike of a direct stroke (``TaskCfg.extra_front_smooth``)."""
        cfg = self.cfg
        w = torch.ones(self.N, NJ, device=self.device)
        if cfg.target_move_probability > 0 and cfg.target_move_smooth < 1:  # the command may jump after a move of the target
            after = (self.mv_since >= 1) & (self.mv_since <= round(cfg.target_move_smooth_s / self.dt)) & ~in_hold.bool()
            w[:, self.stroke_joints] = torch.where(after[:, None], cfg.target_move_smooth, 1.0)
        if self.extra is None or cfg.extra_front_load <= 0:
            return w
        i = self._extra_row(self.row)
        on = (self.direct & (tts > 0) & ~in_hold.bool())
        if getattr(self, "_prepare", False):  # the way to the ready pose is no urgent stroke
            on = on & ~((self.hold == 0) & (self.prep > 0))
        on = on[:, None].float()
        relief = (1 - cfg.extra_front_smooth) * (self.extra_front[i] / cfg.extra_front_load).clamp(0.0, 1.0)
        urgent = self._urgency()
        if urgent is not None:
            relief = torch.maximum(relief, (1 - cfg.extra_urgent_smooth) * urgent)
        return torch.minimum(w, 1 - on * relief)

    def _approach(self, tts, in_hold):
        """Share of the pose terms dropped this tick (N,): an urgent direct stroke on its way to the strike
        (``TaskCfg.extra_urgent_free``)."""
        cfg = self.cfg
        urgent = self._urgency() if cfg.extra_urgent_free > 0 and self.extra is not None else None
        if urgent is None:
            return torch.zeros_like(tts)
        on = (self.direct & ~in_hold.bool() & (tts > cfg.extra_urgent_free_window_s)).float()
        return cfg.extra_urgent_free * urgent.amax(-1) * on

    def _urgency(self):
        """How urgent the current stroke is for each joint (N, NJ) in [0, 1]: by its announcement time, for waist
        and right arm (``TaskCfg.extra_urgent_load``). None when off."""
        cfg = self.cfg
        if cfg.extra_urgent_load <= 0:
            return None
        late, early = cfg.extra_urgent_notice
        u = ((early - self.notice) / (early - late)).clamp(0.0, 1.0)
        joints = torch.zeros(NJ, device=u.device)
        joints[list((2, 5, 8) + RIGHT_ARM)] = 1.0
        return u[:, None] * joints

    def _front_load(self, strike_q):
        """Time-warp strength per row and joint (N, NJ) of direct strokes: see ``TaskCfg.extra_front_load``."""
        cfg = self.cfg
        c = torch.zeros_like(strike_q)
        if cfg.extra_front_load <= 0:
            return c
        arm = torch.tensor(RIGHT_ARM[1:2], device=strike_q.device)  # the shoulder roll
        travel = strike_q[:, arm]
        pose = self.hold_ref[13:13 + NJ][arm] + travel
        left = torch.where(travel > 0, self.soft_hi[arm] - pose, pose - self.soft_lo[arm])  # to the limit ahead
        far, near = cfg.extra_front_margin
        c[:, arm] = cfg.extra_front_load * ((far - left) / (far - near)).clamp(0.0, 1.0) * ((travel.abs() - 0.4) / 0.4).clamp(0.0, 1.0)
        return c

    def _direct_window_rows(self, i):
        tick = torch.round(self.notice / self.dt).long()
        phase = self.direct_window_phases[tick.clamp(0, self.direct_window_max_tick)]
        fitted = (phase >= 0) & (tick <= self.direct_window_max_tick) & ((self.notice - tick*self.dt).abs() < 1e-4)
        row = self.direct_window_rows[i]
        phase = phase.clamp_min(0)
        return row, phase, fitted & self.direct_window_accepted[row, phase]

    def _direct(self, row, r):
        """Direct-stroke reference ``r`` seconds before (after, if negative) the strike of extra row ``row``:
        HOLD -> strike pose over the question's notice, from rest and arriving with the strike velocity, then
        back to rest at HOLD over ``extra_recovery_s`` (N, 75). Root and legs are the HOLD reference."""
        i = FourStrokeTask._extra_row(self, row)
        dq, v = self.extra_q[i], self.extra_dq[i]
        free = getattr(self, "free", None)  # questions asked without a pose (``extra_free``): waist and arm stay at HOLD
        if free is not None and len(free) == len(row):
            dq, v = dq * (~free)[:, None], v * (~free)[:, None]
        pre = (r > 0)[:, None]
        D = torch.where(pre, self.notice.clamp_min(self.dt)[:, None], torch.full_like(dq[:, :1], self.cfg.extra_recovery_s))
        s = (1 - r[:, None] / D).clamp(0.0, 1.0)
        c = self.extra_front[i]  # joints that go ahead of the cubic before the strike (``extra_front_load``)
        urgent = FourStrokeTask._urgency(self)
        if urgent is not None:
            c = torch.maximum(c, self.cfg.extra_urgent_load * urgent[:len(row)])
        u = torch.where(pre, s + c * s * (1 - s).square(), (-r[:, None] / D).expand_as(dq)).clamp(0.0, 1.0)
        du = torch.where(pre, 1 + c * (1 - s) * (1 - 3 * s), torch.ones_like(u))
        rise = u * u * (3 - 2 * u)
        a = torch.where(pre, rise, 1 - rise)
        self._blend = a  # how much of the strike pose the reference has now (the gravity load follows it)
        b = torch.where(pre, u ** 3 - u * u, u ** 3 - 2 * u * u + u) * D
        da = torch.where(pre, 6 * u * (1 - u), -6 * u * (1 - u)) / D * du
        db = torch.where(pre, 3 * u * u - 2 * u, 3 * u * u - 4 * u + 1) * du
        moving = (u < 1) | pre
        straight = None
        cruise = getattr(self.cfg, "extra_cruise_s", (0.0, 0.0))
        if max(cruise) > 0:  # see TaskCfg.extra_cruise_s
            hand = self.family[:len(row)] % 2
            tc = torch.where(hand == 0, cruise[0], cruise[1])[:, None].to(dq.dtype)
            tc = torch.where((self.family[:len(row)] >= 2)[:, None], tc * getattr(self.cfg, "extra_cruise_step", 1.0), tc)
            on = tc > 0
            rr = r[:, None]
            # approach: quintic from rest at HOLD to (strike pose - v tc, v, no acceleration) at tc before the strike
            D1 = (self.notice[:, None] - tc).clamp_min(self.dt)
            s1 = (1 - (rr - tc) / D1).clamp(0.0, 1.0)
            u1 = (s1 + c * s1 * (1 - s1) ** 3).clamp(0.0, 1.0)  # ahead of the quintic early, no acceleration added at its end
            du1 = 1 + c * (1 - s1).square() * (1 - 4 * s1)
            P = lambda x: x ** 3 * (10 - 15 * x + 6 * x * x)  # noqa: E731
            dP = lambda x: 30 * x * x * (1 - x).square()  # noqa: E731
            a1, b1 = P(u1), (-4 * u1 ** 3 + 7 * u1 ** 4 - 3 * u1 ** 5) * D1
            da1, db1 = dP(u1) / D1 * du1, (-12 * u1 * u1 + 28 * u1 ** 3 - 15 * u1 ** 4) * du1
            # recovery: quintic from (strike pose + v tc, v, no acceleration) at tc after the strike to rest at HOLD
            D2 = (self.cfg.extra_recovery_s - tc).clamp_min(self.dt)
            s2 = ((-rr - tc) / D2).clamp(0.0, 1.0)
            brake = float(getattr(self.cfg, "extra_cruise_brake", 0.0))  # see TaskCfg.extra_cruise_brake
            u2 = s2 + brake * s2 * (1 - s2).square()
            du2 = 1 + brake * (1 - s2) * (1 - 3 * s2)
            a2, b2 = 1 - P(u2), (u2 - 6 * u2 ** 3 + 8 * u2 ** 4 - 3 * u2 ** 5) * D2 / (1 + brake)
            da2, db2 = -dP(u2) / D2 * du2, (1 - 18 * u2 * u2 + 32 * u2 ** 3 - 15 * u2 ** 4) * du2 / (1 + brake)
            before, after = rr > tc, rr < -tc
            # position = A * dq + B * v, velocity = dA * dq + dB * v; in the cruise: dq - v r, v
            A = torch.where(before, a1, torch.where(after, a2, torch.ones_like(a1)))
            B = torch.where(before, b1 - tc * a1, torch.where(after, b2 + tc * a2, -rr.expand_as(a1)))
            dA = torch.where(before, da1, torch.where(after, da2, torch.zeros_like(a1)))
            dB = torch.where(before, db1 - tc * da1, torch.where(after, db2 + tc * da2, torch.ones_like(a1)))
            a, b, da, db = torch.where(on, A, a), torch.where(on, B, b), torch.where(on, dA, da), torch.where(on, dB, db)
            moving = torch.where(on, (s2 < 1) | ~after, moving)
            self._blend = a
            w = getattr(self, "extra_ddq", None)
            if w is not None:  # the strike acceleration: t^2 / 2 in the cruise, met by both quintics (pose, rate, acceleration)
                w = w[i]
                if free is not None and len(free) == len(row):
                    w = w * (~free)[:, None]
                if getattr(self.cfg, "extra_cruise_taper", False):
                    # acceleration w (1 - x^4)^2, x = t / tc: velocity w tc (x - 2 x^5 / 5 + x^9 / 9), position
                    # w tc^2 (x^2 / 2 - x^6 / 15 + x^10 / 90); at the ends 32 / 45 w tc and 4 / 9 w tc^2, no acceleration
                    x = (-rr / tc.clamp_min(1e-6)).clamp(-1.0, 1.0)
                    c1, dc1 = 4 / 9 * tc * tc * a1 - 32 / 45 * tc * b1, 4 / 9 * tc * tc * da1 - 32 / 45 * tc * db1
                    c2, dc2 = 4 / 9 * tc * tc * a2 + 32 / 45 * tc * b2, 4 / 9 * tc * tc * da2 + 32 / 45 * tc * db2
                    mid = (tc * tc * (0.5 * x * x - x ** 6 / 15 + x ** 10 / 90)).expand_as(a1)
                    dmid = (tc * (x - 0.4 * x ** 5 + x ** 9 / 9)).expand_as(a1)
                else:
                    half = 0.5 * tc * tc
                    c1 = half * a1 - tc * b1 + (0.5 * u1 ** 3 - u1 ** 4 + 0.5 * u1 ** 5) * D1 * D1
                    dc1 = half * da1 - tc * db1 + (1.5 * u1 * u1 - 4 * u1 ** 3 + 2.5 * u1 ** 4) * D1 * du1
                    # (the acceleration join of the recovery assumes the plain quintic: extra_cruise_brake goes with the taper)
                    c2 = half * a2 + tc * b2 + (0.5 * u2 * u2 - 1.5 * u2 ** 3 + 1.5 * u2 ** 4 - 0.5 * u2 ** 5) * D2 * D2
                    dc2 = half * da2 + tc * db2 + (u2 - 4.5 * u2 * u2 + 6 * u2 ** 3 - 2.5 * u2 ** 4) * D2
                    mid, dmid = (0.5 * rr * rr).expand_as(a1), -rr.expand_as(a1)
                C = torch.where(before, c1, torch.where(after, c2, mid))
                dC = torch.where(before, dc1, torch.where(after, dc2, dmid))
                zero = torch.zeros_like(a1)
                straight = (torch.where(on, C, zero) * w, torch.where(on, dC, zero) * w)
        out = self.hold_ref[None].repeat(len(row), 1)
        q = out[:, 13:13 + NJ] + a * dq + b * v
        rate = da * dq + db * v
        shift = getattr(self, "mv_shift", None)
        follow = float(getattr(self.cfg, "target_move_follow_s", 0.0))
        if follow > 0 and shift is not None and len(shift) == len(row):  # the strike pose follows a move of the target
            x = (self.mv_since.float() * self.dt / follow).clamp(0.0, 1.0)[:, None]
            w, dw = x * x * (3 - 2 * x), 6 * x * (1 - x) / follow
            q, rate = q + a * w * shift, rate + (da * w + a * dw) * shift
        if straight is not None:
            q, rate = q + straight[0], rate + straight[1]
        lvl = getattr(self, "prep_level", None)
        if getattr(self, "_prepare", False) and lvl is not None and len(lvl) == len(row):  # from the ready pose (TaskCfg.prepare_probability)
            offset = (lvl * lvl * (3 - 2 * lvl))[:, None] * self.prep_q[self.prep_side]
            keep = torch.where(pre, 1 - a, torch.zeros_like(a))  # it fades as the strike pose comes in
            q, rate = q + keep * offset, rate - torch.where(pre, da, torch.zeros_like(da)) * offset
            self._ready_share = keep * (lvl * lvl * (3 - 2 * lvl))[:, None]
        if getattr(self, "direct_window", None) is not None:
            from .stroke_window import basis
            bank_row, phase, fitted = self._direct_window_rows(i)
            if free is not None and len(free) == len(row):
                fitted = fitted & ~free
            coeff = self.direct_window[bank_row, phase] * fitted[:, None, None]
            offset, speed, _ = basis(-r, self.direct_window_centers, torch.clamp_min)
            # The fit starts from the feasible, limited source teacher.
            in_box = ((q > self.soft_lo) & (q < self.soft_hi)) | ((q == self.soft_lo) & (rate > 0)) | ((q == self.soft_hi) & (rate < 0))
            rate = torch.where(in_box, rate, 0.)
            q = q.clamp(self.soft_lo, self.soft_hi)
            q[:, self.stroke_joints] += (offset[:,None] @ coeff).squeeze(1)
            rate[:, self.stroke_joints] += (speed[:,None] @ coeff).squeeze(1)
        out[:, 13:13 + NJ] = torch.minimum(torch.maximum(q, self.soft_lo), self.soft_hi)
        if self.cfg.direct_rate_zero_at_limit:
            interior = (q > self.soft_lo) & (q < self.soft_hi)
            inward = ((q == self.soft_lo) & (rate > 0)) | ((q == self.soft_hi) & (rate < 0))
            moving = moving & (interior | inward)
        out[:, 13 + NJ:] = torch.where(moving, rate, torch.zeros_like(v))
        return out

    def _mocap_late(self):
        """The late mocap pose of this tick and its delay, for the tape; nothing when the delay is off."""
        if self.cfg.mocap_delay_ticks[1] <= 0:
            return {}
        newest = self.mocap_ring.shape[1] - 1
        rows = torch.arange(int(self.N), device=self.mocap_ring.device)
        return dict(mocap_late=self.mocap_ring[rows, newest - self.mocap_lag], mocap_lag=self.mocap_lag.float())

    def _state_late(self):
        """Gyro and joint state of this tick as the frame gets them (TaskCfg.state_age_s), for the tape; nothing when off."""
        if self.cfg.state_age_s[1] <= 0:
            return {}
        return dict(state_late=self.sim.state_aged(self.state_age), state_age=self.state_age)

    def state_between(self, s_prev, s, age):
        """``state_late`` for an imagined step: gyro and joint state ``age`` (B,) seconds before state ``s``, linear between
        ``s`` and the state one tick earlier (the learner's model has no physics steps inside a tick; the simulator's own
        ``state_aged`` interpolates between them)."""
        f = (age / self.dt).clamp(0.0, 1.0)[:, None]
        pick = lambda x: torch.cat((x[:, 10:13], x[:, 13:]), -1)  # noqa: E731
        return (1 - f) * pick(s) + f * pick(s_prev)

    def tape(self):
        """Exogenous record of the current tick (cached until the clock advances)."""
        if self._tape is None:
            ref, tts, in_hold, startup = self._reference()
            row = self.row
            tpos, tvel = self.q_pos[row] + self.jit_pos, self.q_vel[row] + self.jit_vel
            idle = startup[:, None]
            # what the Planner got wrong about this stroke (TaskCfg.target_error): the early draw until the refinement
            live = (~startup & ~in_hold.bool()).float()[:, None]
            err = torch.where(((self.refine_at <= 0) | (tts > self.refine_at))[:, None], self.target_err, self.target_err_late) * live
            if self._trace is not None:  # the real Planner's revisions of a recorded ball (TaskCfg.target_trace)
                err = trace_error(self._trace, self.trace_row, self.trace_gain, tts, self.cfg.target_trace_floor_s, self._trace_t0, self._trace_dt) * live
            if max(self.cfg.target_error) > 0 and self.cfg.target_stream_s > 0:  # the stream: an error that shrinks towards the strike
                size = 0.1 + 0.9 * tts.clamp(0.0, 0.45) / 0.35
                white = self.cfg.target_stream_white * self._randn(int(self.N), 3) if self.cfg.target_stream_white > 0 else 0.0
                err = (self.target_z + white) * self._target_error * size[:, None] * live
            obs_tpos = torch.where(idle, self._idle_pos[None], tpos + self.target_bias + err * self._yz)
            obs_tts, obs_tvel = tts + err[:, 0], torch.where(idle, self._idle_vel[None], tvel)
            if getattr(self, "_prepare", False):  # a side is prepared: its median target, the clock standing
                prepping = ~startup & (self.prep > 0)
                obs_tpos = torch.where(prepping[:, None], self.prep_pos[self.prep_side], obs_tpos)
                obs_tvel = torch.where(prepping[:, None], self.prep_vel[self.prep_side], obs_tvel)
                obs_tts = torch.where(prepping, torch.full_like(obs_tts, PREP_TTS), obs_tts)
            self._tape = dict(
                ref=ref, tts=tts, in_hold=in_hold.float(), idle=startup.float(),
                tpos=tpos, tvel=tvel, vin=self.q_vin[row], spin=self.q_spin[row],
                retimed=self.rt_amp.clone(),  # by how much this stroke's strike has moved (s, + = later; TaskCfg.retime_probability)
                table_edge=torch.where(self.direct, self.cfg.extra_table_edge_x, self.cfg.table_edge_x),
                direct=self.direct.float(),
                sign=torch.where(self.family % 2 == 0, 1.0, -1.0),
                family=self.family.float(),
                # what the actor is told: the idle packet before the first ball, else the biased target
                obs_tpos=obs_tpos, obs_tts=obs_tts, obs_tvel=obs_tvel,
                mocap_bias=self.mocap_bias, mocap_rpy=self.mocap_rpy, q0=self.q0,
                mocap_hold=(self.mocap_out > 0).float(), mocap_pose=self.mocap_pose,
                **(dict(noise_scale=self.noise_scale) if self.cfg.quiet_probability > 0 else {}),
                **(dict(mv_cum=self.mv_cum) if self.cfg.target_move_history and self.cfg.target_move_probability > 0 else {}),
                **self._mocap_late(),
                **self._state_late(),
                **(dict(imu_tilt=self.imu_tilt.float(), imu_drift=self.imu_drift) if self.cfg.imu_tilt_probability > 0 else {}),
                load=self._load(),
                smooth=self._smooth(tts, in_hold),
                # a stroke without a pose, from its announcement to shortly after the strike
                swing=torch.maximum((self.free & self.direct & ~in_hold.bool() & (tts > -self.cfg.extra_free_after_s)).float(),
                                    self._approach(tts, in_hold)),
                settled=(self.since_stand.float() * self.dt >= self.cfg.feet_slip_after_stand_s).float(),
                hold_age=self.hold_age.float() * self.dt,
                # weight of the stand controller in the command executed this tick (entry handoff)
                handoff=torch.where(self.entry >= 0, handoff_weight(
                    self.entry.float() * self.dt, self.cfg.entry_handoff_s), torch.zeros_like(tts)),
            )
            if self.timing_aim is not None:
                self._tape["timing_aim"] = self.timing_aim[row]
        return self._tape

    def timed_out(self):
        return self.ep_step >= self.cfg.episode_steps

    # ------------------------------------------------------------------ resets
    def reset(self, ids, initial=False):
        cfg, n, dev = self.cfg, len(ids), self.device
        if cfg.side_run_probability > 0:  # drawn only when enabled; before the episode's first question
            one = self._rand(n) < cfg.side_run_probability
            self.side_lock[ids] = torch.where(one, (self._rand(n) < cfg.side_run_backhand).long(), torch.full_like(self.side_lock[ids], -1))
        self._new_question(ids)
        stand = self._rand(n) < cfg.stand_probability
        long = self._rand(n) < cfg.long_hold_probability
        hold = torch.where(stand, self._randint(*cfg.stand_hold_steps, n), torch.zeros(n, dtype=torch.long, device=dev))
        hold = torch.where(long, self._randint(*cfg.long_hold_steps, n), hold)
        # Reference-state starts: half begin at the announcement, half inside the stroke.
        k0 = self.k[ids]
        mid = (~stand) & (hold == 0) & (self._rand(n) < cfg.midstroke_probability)
        span = (120 - k0).clamp(min=1)
        self.k[ids] = torch.where(mid, k0 + (self._rand(n) * span).long(), k0)
        self.hold[ids] = hold
        if self._prepare:  # no prepare phase before a start inside the stroke
            self.prep[ids] = torch.where(mid, torch.zeros_like(k0), self.prep[ids])
            self.prep_level[ids], self.prep_fake[ids] = 0.0, False
        self.ep_step[ids] = self._randint(0, cfg.episode_steps - 1, n) if initial else 0
        odd = ids % 2 == 1
        self.delay[ids] = odd & (self._rand(n) < cfg.delay_probability)
        if cfg.arm_delay_probability > 0:  # drawn only when enabled: the other draws of older recipes stay what they were
            self.arm_delay[ids] = self._rand(n) < cfg.arm_delay_probability
        if cfg.quiet_probability > 0:  # drawn only when enabled, as above
            quiet = self._rand(n) < cfg.quiet_probability
            self.noise_scale[ids] = torch.where(quiet, self._rand(n) * cfg.quiet_noise, torch.ones(n, device=dev))
        self.mocap_bias[ids] = self._randn(n, 3) * torch.tensor(cfg.mocap_bias, device=dev)
        self.mocap_rpy[ids] = self._randn(n, 3) * torch.tensor(cfg.mocap_rpy_bias, device=dev)
        self._tape = None
        ref = self._reference()[0][ids]
        s = ref.clone()
        s[:, 0:2] += (self._rand(n, 2) * 2 - 1) * cfg.rsi_xy
        s[:, 2] += cfg.rsi_lift
        s[:, 3:7] = quat_mul(quat_from_yaw((self._rand(n) * 2 - 1) * cfg.rsi_yaw), s[:, 3:7])
        joints = s[:, 13:13 + NJ] + (self._rand(n, NJ) * 2 - 1) * cfg.rsi_joint
        s[:, 13:13 + NJ] = torch.minimum(torch.maximum(joints, self.soft_lo), self.soft_hi)
        # Default stand: the deploy entry pose, displaced from the station and yawed.
        d = torch.zeros(n, 75, device=dev)
        d[:, 0] = cfg.stand_x[0] + self._rand(n) * (cfg.stand_x[1] - cfg.stand_x[0])
        d[:, 2] = 1.0684
        d[:, 3:7] = quat_from_yaw((self._rand(n) * 2 - 1) * cfg.stand_yaw)
        d[:, 13:13 + NJ] = self.q0[ids]
        if cfg.stance_blend_probability > 0:  # drawn only when enabled
            blend = self._rand(n) * (self._rand(n) < cfg.stance_blend_probability).float()
            d[:, 13:13 + NJ] += blend[:, None] * (self._hold_joints - self.default_q)[None]
            d[:, 2] += blend * (self.hold_ref[2] - 1.0684)
        self.entry[ids] = -1
        self.hold_age[ids] = 0
        self.since_stand[ids] = torch.where(stand, torch.zeros_like(self.k[ids]), torch.full_like(self.k[ids], 10 ** 6))
        self.mocap_out[ids] = 0
        if cfg.entry_handoff_s > 0 and cfg.entry_handoff_probability > 0:  # drawn only when enabled
            handed = stand & (self._rand(n) < cfg.entry_handoff_probability)
            self.entry[ids] = torch.where(handed, torch.zeros_like(self.k[ids]), self.entry[ids])
        start = torch.where(stand[:, None], d, s)
        if cfg.mocap_delay_ticks[1] > 0:  # drawn only when enabled; an episode starts with its own pose in every slot
            lo, hi = cfg.mocap_delay_ticks
            self.mocap_lag[ids] = self._randint(lo, hi, n)
            self.mocap_ring[ids] = start[:, None, :7]
        if cfg.state_age_s[1] > 0:  # drawn only when enabled
            lo, hi = cfg.state_age_s
            self.state_age[ids] = lo + self._rand(n) * (hi - lo)
        if cfg.imu_tilt_probability > 0:  # drawn only when enabled; the wander starts anywhere in its own spread
            self.imu_tilt[ids] = self._rand(n) < cfg.imu_tilt_probability
            self.imu_drift[ids] = torch.cat((self._randn(n, 2) * self._imu_drift_sd, torch.zeros(n, 1, device=dev)), -1)
        self.sim.set_state(ids, start)

    # ------------------------------------------------------------------ action contract
    def qdes(self, a, q0=None):
        """Raw action -> commanded PD target: affine, clamped to the soft limits, head at default."""
        q0 = self.q0 if q0 is None else q0
        q = torch.minimum(torch.maximum(q0 + self.scale * a, self.soft_lo), self.soft_hi)
        return torch.where(self.active.bool(), q, q0)

    def gains(self, ctx):
        """The worlds' policy PD gains from the simulation context (WarpSim._randomize)."""
        mid, half = self._pd_log
        kp = self.policy_kp * torch.exp(mid + half * ctx[:, 5:5 + NJ])
        if self.sim.fit_kp is not None:  # the stiffness the identified actuators realize (SimCfg.actuator_fit)
            lo, hi = self.sim.cfg.actuator_blend
            lam = 0.5 * (lo + hi) + 0.5 * (hi - lo) * ctx[:, 5 + 2 * NJ]
            kp = kp * (1.0 + lam[:, None] * (self.sim.fit_kp[None] - 1.0))
        return kp, self.policy_kd * torch.exp(mid + half * ctx[:, 5 + NJ:5 + 2 * NJ])

    def handoff(self, s, q_exec, tape, kp, kd):
        """The command of a tick inside the entry handoff, for policy command ``q_exec`` and the
        world's policy gains ``kp``, ``kd``.

        The Runner cross-fades the two PD torque laws with stand weight ``h``:
        ``tau = h [kps (q0 - q) - kds qd] + (1 - h) [kp (q_exec - q) - kd qd]``, sent as one PD with
        blended gains and a stiffness-weighted target. Returns ``(q_model, q_pd, kp_pd, kd_pd)``:
        what the simulator executes, and ``q_model``, the target that gives the same torque under
        the policy gains at state ``s``. The learned dynamics take ``q_model``, so they need no new
        input, and the policy's authority ``d q_model / d q_exec = 1 - h`` is in the gradient.
        """
        h = tape["handoff"][:, None]
        q, qd, q0 = s[:, 13:13 + NJ], s[:, 13 + NJ:], tape["q0"]
        kp_pd = h * self.stand_kp + (1 - h) * kp
        kd_pd = h * self.stand_kd + (1 - h) * kd
        q_pd = (h * self.stand_kp * q0 + (1 - h) * kp * q_exec) / kp_pd
        q_model = q + (kp_pd * (q_pd - q) - (kd_pd - kd) * qd) / kp
        return torch.where(h > 0, q_model, q_exec), q_pd, kp_pd, kd_pd

    # ------------------------------------------------------------------ observation
    def frame(self, s, a_prev, tape, noise=True, clean_twin=False):
        """The deployed 110-D ``hitter_pure`` frame for state ``s``. ``clean_twin``: also the same frame (the same noise
        draws) as a mocap without this episode's attitude bias ``mocap_rpy`` would give it - what the teacher of
        ``tools/distill_tilt.py`` is shown."""
        cfg = self.cfg
        p, quat, w, q, qd = s[:, 0:3], s[:, 3:7], s[:, 10:13], s[:, 13:13 + NJ], s[:, 13 + NJ:]
        imu = quat  # the pelvis IMU's attitude: this tick's, whatever happens to the mocap pose below
        if "state_late" in tape:  # gyro and joints as they were some ms before the tick (TaskCfg.state_age_s)
            late = tape["state_late"]
            w, q, qd = late[:, 0:3], late[:, 3:3 + NJ], late[:, 3 + NJ:]
            if "imu_tilt" in tape:  # the IMU sample comes with the gyro's: as old, turned back by the rate over that time
                imu = quat_mul(imu, quat_exp(-w * tape["state_age"][:, None]))
        if "mocap_late" in tape:  # mocap latency: the base pose of ``mocap_lag`` ticks ago (TaskCfg.mocap_delay_ticks)
            late = tape["mocap_lag"][:, None] > 0
            if cfg.mocap_delay_hold_only:
                late = late & (tape["in_hold"][:, None] > 0.5)
            p, quat = torch.where(late, tape["mocap_late"][:, :3], p), torch.where(late, tape["mocap_late"][:, 3:7], quat)
        held = tape["mocap_hold"][:, None] > 0  # mocap dropout: the last received base pose, unchanged
        p, quat = torch.where(held, tape["mocap_pose"][:, :3], p), torch.where(held, tape["mocap_pose"][:, 3:7], quat)
        p_m = p + tape["mocap_bias"]
        rpy = tape["mocap_rpy"]
        tpos = tape["obs_tpos"]
        mocap_quat, jitter, on_imu = quat, torch.zeros_like(rpy), None
        if "imu_tilt" in tape:  # roll / pitch from the pelvis IMU, heading from the mocap pose (TaskCfg.imu_tilt_probability)
            on_imu = tape["imu_tilt"][:, None] > 0.5
            mixed = quat_mul(yaw_quat(quat), quat_mul(quat_conj(yaw_quat(imu)), imu))
            quat = torch.where(on_imu, mixed, quat)
        if noise:
            k = tape["noise_scale"][:, None] if "noise_scale" in tape else 1.0  # a quiet world (TaskCfg.quiet_probability)
            uniform = lambda x, half: x + (torch.rand_like(x) * 2 - 1) * half * k  # noqa: E731
            w, q, qd = uniform(w, cfg.noise_gyro), uniform(q, cfg.noise_joint_pos), uniform(qd, cfg.noise_joint_vel)
            fresh = (~held).float() * k  # a held sample is one sample: no new measurement noise
            p_m = p_m + torch.randn_like(p_m) * self._mocap_noise * fresh
            jitter = torch.randn_like(rpy) * self._mocap_rpy_noise
            if on_imu is None:
                jitter = jitter * fresh
            else:  # the IMU's roll / pitch are new every tick, also while the mocap pose is held; and they wander
                live = torch.cat((torch.where(on_imu, torch.ones_like(fresh) * k, fresh).expand(-1, 2), fresh), -1)
                jitter = jitter * live + tape["imu_drift"] * on_imu * k
            rpy = rpy + jitter
            tpos = tpos + torch.randn_like(tpos) * cfg.target_noise * (1 - tape["idle"])[:, None] * k
        R = quat_to_matrix(quat_mul(quat, quat_exp(rpy)))
        forward = R[:, :2, 0]
        forward = forward / forward.norm(dim=-1, keepdim=True).clamp_min(1e-6)
        gravity = -R[:, 2, :]
        if noise and on_imu is not None and cfg.imu_gravity_noise > 0:  # drawn only when enabled (TaskCfg.imu_gravity_noise)
            gravity = gravity + (torch.rand_like(gravity) * 2 - 1) * cfg.imu_gravity_noise * k * on_imu
        out = torch.cat((
            w, q - tape["q0"], qd, a_prev * self.active, gravity, forward,
            -p_m[:, :2], tpos - p_m, tape["obs_tvel"], tape.get("obs_tts", tape["tts"])[:, None],  # tapes made by hand have one clock
        ), -1)
        if not clean_twin:
            return out
        # the attitude columns (96-100) of a calibrated mocap: its own (late, held) attitude, the same white noise, no bias,
        # no IMU in it (in an episode whose tilt is the IMU's the teacher is shown what the mocap would have given)
        if on_imu is not None:
            jitter = jitter - tape["imu_drift"] * on_imu * (tape["noise_scale"][:, None] if "noise_scale" in tape else 1.0) * float(noise)
        R = quat_to_matrix(quat_mul(mocap_quat, quat_exp(jitter)))
        forward = R[:, :2, 0]
        forward = forward / forward.norm(dim=-1, keepdim=True).clamp_min(1e-6)
        return out, torch.cat((out[:, :96], -R[:, 2, :], forward, out[:, 101:]), -1)

    # ------------------------------------------------------------------ reward and termination
    def table_depth(self, bodies, clearance=0.0, soft=False, edge=None):
        """How far the blade rim, handle or hand reaches below the table top beyond its near edge:
        per point (B, 10). ``soft`` blends the edge in over 2 cm ahead of it (for the reward).
        ``edge`` (B,) is the station-relative edge per row (the tape's), ``table_edge_x`` otherwise."""
        cfg = self.cfg
        edge = cfg.table_edge_x if edge is None else edge[:, None]
        pos, rot = bodies[0][:, self.wrist], bodies[1][:, self.wrist]
        pts = pos[:, None] + (rot[:, None] @ self.keepout_local[None, :, :, None])[..., 0]
        over = torch.sigmoid((pts[..., 0] - edge + 0.02) / 0.01) if soft else (pts[..., 0] > edge).float()
        return (cfg.table_top_z + clearance - pts[..., 2]).clamp_min(0.0) * over

    @staticmethod
    def shifted_history(obs, cum_history, cum_now):
        """TaskCfg.target_move_history: the frames ``obs`` (B, frames, 110, oldest first, the newest last) with the target
        columns of each frame moved by what the target has moved since that frame was taken: ``cum_history``
        (B, frames - 1, 3) is the tape's ``mv_cum`` at the older frames, ``cum_now`` (B, 3) at the newest."""
        shift = cum_now[:, None] - torch.cat((cum_history, cum_now[:, None]), 1)
        return torch.cat((obs[..., :103], obs[..., 103:106] + shift, obs[..., 106:]), -1)

    def executed(self, q_cmd, q_prev, delay, arm_delay):
        """The joint targets the plant gets this tick: the last tick's for every joint of a delay world, and for the arm
        joints of an episode with ``arm_delay`` (TaskCfg.arm_delay_probability)."""
        late = delay[:, None] | (arm_delay[:, None] & self.arm_joints[None])
        return torch.where(late, q_prev, q_cmd)

    def racket(self, bodies, sign):
        pos, rot, omega, vel = bodies
        R = rot[:, self.wrist]
        arm = (R @ self.racket_offset[..., None])[..., 0]
        return (pos[:, self.wrist] + arm, vel[:, self.wrist] + torch.cross(omega[:, self.wrist], arm, dim=-1),
                R[:, :, 1] * sign[:, None])

    def reference_bodies(self, ref):
        """Kinematics of reference states (any leading shape); references carry no gradient."""
        with torch.no_grad():
            flat = self.kin(ref.reshape(-1, ref.shape[-1]))
        return tuple(x.reshape(*ref.shape[:-1], *x.shape[1:]) for x in flat)

    def _hold_upright(self, s, ref, in_hold, hold_age):
        """``hold_upright``: the pelvis' roll and pitch against the reference's (the difference of gravity's horizontal parts
        in the two root frames = rad for small angles) at a kernel of ``hold_upright_std``, in a hold at least
        ``hold_upright_after_s`` old. A reward in [0, weight]; heading and place are not this term's."""
        cfg = self.cfg
        lean = (represent(s)[:, 1:3] - represent(ref)[:, 1:3]).square().sum(-1)
        on = in_hold.float() * (hold_age >= cfg.hold_upright_after_s).float()
        return cfg.hold_upright * on * torch.exp(-lean / cfg.hold_upright_std ** 2)

    def _arm_rest(self, q, qd, ref, in_hold, hold_age=None, tts=None):
        """TaskCfg.arm_rest: both arms against the reference (HOLD, at rest) while the reference is in its hold (once the hold is
        ``arm_rest_after_s`` old, ``hold_age`` in s) and, with ``arm_rest_return_s``, at the end of the stroke once the strike
        is that long past (``tts`` = time to the strike, s); 0 there, down to -weight."""
        cfg, arms = self.cfg, self.both_arms
        if cfg.arm_rest_after_s > 0 and hold_age is not None:
            in_hold = in_hold.float() * (hold_age >= cfg.arm_rest_after_s).float()
        if cfg.arm_rest_return_s > 0 and tts is not None:  # the end of the stroke too: the reference is back at HOLD
            in_hold = torch.maximum(in_hold.float(), (tts < -cfg.arm_rest_return_s).float())
        err = (q[:, arms] - ref[:, 13 + arms]).square().mean(-1)
        rate = (qd[:, arms] - ref[:, 13 + NJ + arms]).square().mean(-1)
        pose = torch.exp(-err / cfg.arm_rest_std ** 2)
        if cfg.arm_rest_wide_std > 0:  # a slope far from HOLD too
            pose = 0.5 * (pose + torch.exp(-err / cfg.arm_rest_wide_std ** 2))
        return cfg.arm_rest * in_hold.float() * (0.5 * (pose + torch.exp(-rate / cfg.arm_rest_speed_std ** 2)) - 1.0)

    def _step_reach(self, feet_xy, ref_feet_xy, in_hold):
        """``step_reach``: the feet's horizontal distance from the reference's, (B, feet, 2); 0 with the feet in place, down
        to -weight. With ``step_reach_in_hold`` off, nothing while the reference is in its hold."""
        cfg = self.cfg
        away = (feet_xy - ref_feet_xy).square().sum(-1).mean(-1)
        term = cfg.step_reach * (torch.exp(-away / cfg.step_reach_std ** 2) - 1.0)
        return term if cfg.step_reach_in_hold else term * (1.0 - in_hold.float())

    def _trunk_still(self, qd, ref, in_hold, hold_age=None):
        """TaskCfg.trunk_still: the three waist joints' rates against the reference's (zero in a hold) while the reference is in
        its hold (once the hold is ``trunk_still_after_s`` old, ``hold_age`` in s); 0 with the waist at rest, down to -weight."""
        cfg, waist = self.cfg, self.stroke_joints[:3]
        on = in_hold.float()
        if cfg.trunk_still_after_s > 0 and hold_age is not None:
            on = on * (hold_age >= cfg.trunk_still_after_s).float()
        rate = (qd[:, waist] - ref[:, 13 + NJ + waist]).square().sum(-1)
        return cfg.trunk_still * on * (torch.exp(-rate / cfg.trunk_still_rate_std ** 2) - 1.0)

    def _slow_hold(self, tape):
        """Ticks at which ``hold_action_slow`` counts: in the hold after a stroke, once it is ``hold_action_slow_after_s``
        old. Not before the first ball: there the stand controller's handoff runs and every model is quiet on the robot."""
        return (tape["in_hold"] > 0.5) & (tape["idle"] < 0.5) & (tape["hold_age"] >= self.cfg.hold_action_slow_after_s)

    def _slow_weight(self, tape):
        """Share of ``hold_action_slow`` this tick: all of it in a world without sensor noise, none under the whole noise
        (there the command answers the noise, which the term is not about); every world when there are no quiet ones."""
        on = self._slow_hold(tape).float()
        return on * (1.0 - tape["noise_scale"]).clamp(0.0, 1.0) if "noise_scale" in tape else on

    def slow_action(self, a_slow, a, tape):
        """The two running means of the action after this tick (``TaskCfg.hold_action_slow``; ``tape`` of the reached
        tick), side by side (N, 2 NJ): the mean of the action and the mean of that mean, each over
        ``hold_action_slow_tau_s``, where the term counts; both are the action itself elsewhere."""
        alpha = self.dt / self.cfg.hold_action_slow_tau_s
        m1, m2 = a_slow[:, :NJ], a_slow[:, NJ:]
        m1 = m1 + alpha * (a - m1)
        m2 = m2 + alpha * (m1 - m2)
        return torch.where(self._slow_hold(tape)[:, None], torch.cat((m1, m2), -1), torch.cat((a, a), -1))

    @staticmethod
    def slow_part(a_slow, a):
        """What of the action neither stands still nor creeps steadily: a - 2 mean + mean of the mean (the running-mean
        filter applied twice: a ramp leaves nothing, a swing at 0.5 Hz nearly all of itself)."""
        return a - 2 * a_slow[:, :NJ] + a_slow[:, NJ:]

    def reward(self, s, a, a_prev, tape, detail=False, ref_bodies=None, a_prev2=None, s_prev=None, q_exec=None, a_slow=None):
        """Reward of reaching ``s`` with action ``a`` under the tape of the reached tick (dt-scaled).
        ``a_prev2`` is the action before ``a_prev``; without it the second-difference term is zero.
        ``s_prev`` and ``q_exec`` are the state the tick started from and the PD target it ran with: the torque
        the command asked for (``torque_limit``); without them that term is zero. ``a_slow``: the running means of the
        actions before this one (``slow_action``); without it ``hold_action_slow`` is zero."""
        cfg, ref = self.cfg, tape["ref"]
        bodies = self.kin(s)
        if ref_bodies is None:
            ref_bodies = self.reference_bodies(ref)
        weights = dict(TRACK_WEIGHTS, feet_pos=cfg.feet_position, feet_height=cfg.feet_height,
                       root_height=cfg.root_height, trunk_ori=cfg.trunk_upright, feet_ori=cfg.feet_flat,
                       root_xy=cfg.station, feet_station=cfg.feet_station, root_heading=cfg.heading,
                       feet_heading=cfg.feet_heading)
        tracked = tracking_terms(s, bodies, ref, ref_bodies, self.track, self.feet,
                                 cfg.feet_position_std, cfg.root_height_std, cfg.feet_height_std,
                                 self.trunk, cfg.trunk_upright_std, cfg.feet_flat_std if cfg.feet_flat > 0 else None,
                                 ((cfg.station_std, cfg.feet_station_std, cfg.heading_std)
                                  + ((cfg.feet_heading_std,) if cfg.feet_heading > 0 else ()))
                                 if cfg.station + cfg.feet_station + cfg.heading > 0 else None,
                                 weight=(1 - tape["swing"][:, None] * self.upper)
                                 if "swing" in tape and (cfg.extra_free + cfg.extra_urgent_free > 0 or self._row_free) else None)
        terms = {k: weights[k] * v for k, v in tracked.items()}
        smooth = tape["smooth"] if "smooth" in tape else 1.0  # per joint: TaskCfg.extra_front_smooth
        rate = (smooth * (a - a_prev).square()).sum(-1)
        terms["action_rate"] = cfg.action_rate * rate
        terms["hold_action_rate"] = cfg.hold_action_rate * tape["in_hold"] * rate
        if cfg.hold_action_slow != 0:
            terms["hold_action_slow"] = (cfg.hold_action_slow * self._slow_weight(tape)
                                         * (self.slow_scale * self.slow_part(a_slow, a)).square().sum(-1)
                                         if a_slow is not None else torch.zeros_like(rate))
        terms["action_accel"] = cfg.action_accel * (
            (smooth * (a - 2 * a_prev + a_prev2).square()).sum(-1) if a_prev2 is not None else torch.zeros_like(rate))
        q = s[:, 13:13 + NJ]
        terms["joint_limit"] = cfg.joint_limit * ((self.soft_lo - q).clamp_min(0) + (q - self.soft_hi).clamp_min(0)).sum(-1)
        # Strike interface: racket on the moving contact path, at the commanded velocity and face.
        tts = tape["tts"]
        gate = ((tts.abs() <= cfg.strike_window_s + 1e-6) & (tape["in_hold"] < 0.5)).float()
        rpos, rvel, rnormal = self.racket(bodies, tape["sign"])
        tvel = tape["tvel"]
        path = tape["tpos"] - tvel * tts[:, None]
        tnormal = tvel / (tvel.norm(dim=-1, keepdim=True) + 1e-6)
        # The straight contact path of a low ball struck upwards runs below the table top and through
        # its near edge (Gate3: the blade rim clipped the edge on 8 of 26 strokes). The path is
        # lifted so that a blade on it clears the top wherever it reaches beyond the edge, and climbs
        # to that height at 45 degrees over the last centimetres before the edge.
        reach = cfg.blade_radius * (1 - tnormal.square()).clamp_min(0.0).sqrt()  # blade half-extent per world axis
        edge = tape["table_edge"]
        before = (edge - reach[:, 0] - path[:, 0]).clamp_min(0.0)  # still to go until the rim is over the edge
        floor = cfg.table_top_z + cfg.table_clearance + reach[:, 2] - before
        path = torch.cat((path[:, :2], torch.maximum(path[:, 2], floor)[:, None]), -1)
        cos = (rnormal * tnormal).sum(-1)
        fine = cfg.strike_fine_share
        k = lambda err, std, tight: (1 - fine) * torch.exp(-err / std ** 2) + fine * torch.exp(-err / tight ** 2)  # noqa: E731
        terms["racket_position"] = cfg.racket_position * gate * k(
            (rpos - path).square().sum(-1), cfg.racket_position_std, cfg.racket_position_fine_std)
        terms["racket_blade"] = cfg.racket_blade * gate * torch.exp(-(rpos - path).square().sum(-1) / cfg.racket_blade_std ** 2)
        terms["racket_velocity"] = cfg.racket_velocity * gate * k(
            (rvel - tvel).square().sum(-1), cfg.racket_velocity_std, cfg.racket_velocity_fine_std)
        terms["racket_normal"] = cfg.racket_normal * gate * k(2 * (1 - cos), cfg.racket_normal_std, cfg.racket_normal_fine_std)
        terms["racket_drive"] = cfg.racket_drive * gate * (
            (rvel * tnormal).sum(-1) / (tvel.norm(dim=-1) + 1e-6)).clamp(0.0, 1.0)
        direct = tape["direct"]  # extra-bank questions: three terms of their own (see TaskCfg.direct_arm)
        posed = direct * (1 - tape["swing"]) if "swing" in tape else direct  # the pose terms: not while a free stroke swings
        arm_err = (q[:, self.stroke_joints] - ref[:, 13 + self.stroke_joints]).square().mean(-1)
        wide, tight = cfg.direct_arm_std
        terms["direct_arm"] = cfg.direct_arm * posed * (1 - tape["in_hold"]) * 0.5 * (
            torch.exp(-arm_err / wide ** 2) + torch.exp(-arm_err / tight ** 2))
        command = self.default_q[self.stroke_joints] + self.scale[self.stroke_joints] * a[:, self.stroke_joints]
        lead = ref[:, 13 + self.stroke_joints] + self.action_lead * ref[:, 13 + NJ + self.stroke_joints] + tape["load"]
        terms["direct_action"] = cfg.direct_action * posed * (1 - tape["in_hold"]) * torch.exp(
            -(command - lead).square().mean(-1) / cfg.direct_action_std ** 2)
        terms["direct_face"] = cfg.direct_face * direct * gate * 0.5 * (1 + cos)
        terms["direct_drive"] = cfg.direct_drive * direct * gate * (
            (rvel * tnormal).sum(-1) / (tvel.norm(dim=-1) + 1e-6)).clamp(0.0, 1.0)
        hips = self.hip_roll
        press = (self.default_q[hips] + self.scale[hips] * a[:, hips] - q[:, hips]).square().mean(-1)
        terms["stance_command"] = cfg.stance_command * tape["settled"] * tape["in_hold"].float() * torch.exp(
            -press / cfg.stance_command_std ** 2)
        roll = self.stroke_joints[1:2]  # a tensor index of one (a 0-dim one cannot be captured in a CUDA graph)
        terms["direct_waist_roll"] = cfg.direct_waist_roll * posed * (1 - tape["in_hold"]) * torch.exp(
            -(q[:, roll] - ref[:, 13 + roll]).square().sum(-1) / cfg.direct_waist_roll_std ** 2)
        waist = self.stroke_joints[:3]
        rest = ((tts > cfg.left_arm_before_s) | (tts < -cfg.waist_rest_after_s) | (tape["in_hold"] > 0.5)).float()
        waist_q = (q[:, waist] - ref[:, 13 + waist]).square().mean(-1)
        waist_qd = (s[:, 13 + NJ + waist] - ref[:, 13 + NJ + waist]).square().mean(-1)
        terms["waist_rest"] = cfg.waist_rest * rest * 0.5 * (
            torch.exp(-waist_q / cfg.waist_rest_std ** 2) + torch.exp(-waist_qd / cfg.waist_rest_speed_std ** 2))
        if cfg.recovery_weight:
            from .stroke_window import recovery_phase

            phase = recovery_phase(-tts) * (1.0 - tape["in_hold"])
            rate = s[:, 13 + NJ + self.stroke_joints]
            # Allowed residual speed decreases smoothly; no pressure to brake at impact.
            over = (rate.abs() / self.stroke_speed - (1.0 - 0.85 * phase[:, None])).clamp_min(0)
            # A waist moving towards the ready pose already earns credit for recovery.
            pitch_roll = self.stroke_joints[1:3]
            projected = q[:, pitch_roll] + 0.08 * rate[:, 1:3] - tape["q0"][:, pitch_roll]
            err = (projected.abs() - 0.04).clamp_min(0) / 0.12
            # Pseudo-Huber keeps a restoring gradient even outside the joint range.
            terms["follow_through"] = -cfg.recovery_weight * phase * (
                (torch.sqrt(1 + over.square()) - 1).mean(-1)
                + (torch.sqrt(1 + err.square()) - 1).mean(-1))
        drift = (s[:, 7:9] - ref[:, 7:9]).square().sum(-1)  # the pelvis' horizontal velocity against the reference's
        tilt_rate = (s[:, 10:12] - ref[:, 10:12]).square().sum(-1)  # its roll and pitch rate
        still = tape["in_hold"].float() if cfg.hold_still_hold_only else rest
        if cfg.hold_still_after_s > 0:
            still = still * (tape["hold_age"] >= cfg.hold_still_after_s).float()
        if cfg.hold_still_heading_std > 0:  # angle^2 between the pelvis and the reference's, from the quaternions
            turned = 4.0 * (1.0 - (s[:, 3:7] * ref[:, 3:7]).sum(-1).square()).clamp_min(0.0)
            terms["hold_still"] = cfg.hold_still * still * (
                torch.exp(-drift / cfg.hold_still_speed_std ** 2) + torch.exp(-tilt_rate / cfg.hold_still_rate_std ** 2)
                + torch.exp(-turned / cfg.hold_still_heading_std ** 2)) / 3.0
        else:
            terms["hold_still"] = cfg.hold_still * still * 0.5 * (
                torch.exp(-drift / cfg.hold_still_speed_std ** 2) + torch.exp(-tilt_rate / cfg.hold_still_rate_std ** 2))
        if cfg.hold_upright > 0:  # the pelvis' roll and pitch against the reference's in the settled hold
            terms["hold_upright"] = self._hold_upright(s, ref, tape["in_hold"], tape["hold_age"])
        if cfg.trunk_still > 0:  # the waist joints' rates in the hold (the pelvis is hold_still's)
            terms["trunk_still"] = self._trunk_still(s[:, 13 + NJ:13 + 2 * NJ], ref, tape["in_hold"], tape["hold_age"])
        feet = self.track[self.feet]
        slip = (bodies[3][:, feet, :2] - ref_bodies[3][:, feet, :2]).square().sum(-1).mean(-1)
        terms["feet_slip"] = cfg.feet_slip * tape["settled"] * torch.exp(-slip / cfg.feet_slip_std ** 2)
        if cfg.step_reach > 0:
            terms["step_reach"] = self._step_reach(bodies[0][:, feet, :2], ref_bodies[0][:, feet, :2], tape["in_hold"])
        stroke = ((tts < cfg.left_arm_before_s) & (tts > -cfg.left_arm_after_s) & (tape["in_hold"] < 0.5)).float()
        left_q = (q[:, self.left_arm] - ref[:, 13 + self.left_arm]).square().mean(-1)
        left_qd = (s[:, 13 + NJ + self.left_arm] - ref[:, 13 + NJ + self.left_arm]).square().mean(-1)
        terms["left_arm"] = cfg.left_arm * (1 - stroke) * 0.5 * (
            torch.exp(-left_q / cfg.left_arm_std ** 2) + torch.exp(-left_qd / cfg.left_arm_speed_std ** 2))
        if cfg.arm_rest > 0:
            terms["arm_rest"] = self._arm_rest(q, s[:, 13 + NJ:13 + 2 * NJ], ref, tape["in_hold"], tape["hold_age"], tts)
        at_ball = torch.exp(-(rpos - tape["tpos"]).square().sum(-1) / cfg.landing_reach_std ** 2) if cfg.landing_reach_std > 0 else 1.0
        v_exe, w_exe = paddle_contact(tape["vin"], rvel, rnormal, tape["spin"], with_spin=True)
        v_cmd, w_cmd = paddle_contact(tape["vin"], tvel, tnormal, tape["spin"], with_spin=True)
        out_err = (v_exe - v_cmd).square().sum(-1)
        terms["return_velocity"] = cfg.return_velocity * gate * at_ball * k(out_err, cfg.return_velocity_std, cfg.return_velocity_fine_std)
        if cfg.landing > 0 or detail:
            # Both balls leave from the commanded strike point: where the racket is is the position terms' business.
            both = flight_landing(torch.cat((tape["tpos"], tape["tpos"])), torch.cat((v_exe, v_cmd)), torch.cat((w_exe, w_cmd)))
            land_err = (both[:len(v_exe)] - both[len(v_exe):]).square().sum(-1)  # one pass for the two flights
            terms["landing"] = cfg.landing * gate * at_ball * k(land_err, cfg.landing_std, cfg.landing_fine_std)
        face_rate = torch.cross(bodies[2][:, self.wrist], rnormal, dim=-1).norm(dim=-1)  # rad/s: how fast the face direction turns
        if cfg.racket_steady > 0:
            near = ((tts.abs() <= cfg.racket_steady_window_s + 1e-6) & (tape["in_hold"] < 0.5)).float()
            share = torch.where(tape["family"] >= 2, cfg.racket_steady_step, 1.0)
            terms["racket_steady"] = cfg.racket_steady * share * near * torch.exp(-face_rate.square() / cfg.racket_steady_std ** 2)
        if cfg.racket_swing > 0:
            speed = rvel.norm(dim=-1)
            along = ((rvel * tnormal).sum(-1) / (speed + 1e-6)).clamp(-1.0, 1.0)  # cos of the angle to the command
            share = torch.where(tape["family"] >= 2, cfg.racket_swing_step, 1.0)
            terms["racket_swing"] = cfg.racket_swing * share * gate * (speed / (tvel.norm(dim=-1) + 1e-6)).clamp(0.0, 1.0) * torch.exp(
                -2 * (1 - along) / cfg.racket_swing_std ** 2)
        depth = self.table_depth(bodies, cfg.table_clearance, soft=True, edge=edge)
        terms["table_keepout"] = cfg.table_keepout * (1 - torch.exp(-depth.square().sum(-1) / cfg.table_keepout_std ** 2))
        if s_prev is not None and q_exec is not None:
            demand = self.torque_demand(s_prev, q_exec)
            terms["torque_limit"] = cfg.torque_limit * torch.where(tape["family"] >= 2, cfg.torque_limit_step, 1.0) * (
                demand - cfg.torque_limit_margin).clamp_min(0.0).square().sum(-1)
        else:
            demand = torch.zeros_like(q)
            terms["torque_limit"] = torch.zeros_like(rate)
        beyond = ((self.hard_lo + cfg.range_keepout_margin - q).clamp_min(0) + (q - self.hard_hi + cfg.range_keepout_margin).clamp_min(0)) * self.keepout
        if cfg.range_keepout_lookahead_s > 0:
            projected = projected_range_excess(q, s[:, 13 + NJ:], self.hard_lo, self.hard_hi,
                                               cfg.range_keepout_lookahead_s, cfg.range_keepout_margin,
                                               torch.clamp_min).abs() * self.keepout
            beyond = torch.maximum(beyond, projected)
        terms["range_keepout"] = cfg.range_keepout * (1 - torch.exp(-beyond.square().sum(-1) / cfg.range_keepout_std ** 2))
        total = self.dt * sum(terms.values())
        if not detail:
            return total
        info = dict(terms=terms, racket_pos_err=(rpos - tape["tpos"]).norm(dim=-1), racket_dp=rpos - tape["tpos"],  # signed, world axes
                    racket_along=((rpos - tape["tpos"]) * tnormal).sum(-1),  # signed, along the commanded velocity: < 0 = late
                    table_depth=self.table_depth(bodies, edge=edge).amax(-1),
                    racket_vel_err=(rvel - tvel).norm(dim=-1), racket_cos=cos, racket_approach=(rvel * rnormal).sum(-1),
                    return_err=out_err.sqrt(), landing_err=land_err.sqrt(), face_rate=face_rate,
                    torque_ratio=demand.amax(-1),
                    range_excess=(((self.hard_lo - q).clamp_min(0) + (q - self.hard_hi).clamp_min(0)) * self.active).amax(-1))
        return total, info

    def torque_demand(self, s, q_exec):
        """PD torque a command asks for in state ``s`` as a share of each motor's limit (N, NJ), at the nominal
        policy gains. The plant clamps it: above 1 the motor is saturated."""
        tau = self.policy_kp * (q_exec - s[:, 13:13 + NJ]) - self.policy_kd * s[:, 13 + NJ:13 + 2 * NJ]
        return tau.abs() / self.effort.clamp_min(1e-6) * self.active

    def term_prob(self, s, tape):
        return soft_termination(s, tape["ref"], self.cfg.termination_softness)

    def terminated(self, s, tape):
        return termination_error(s, tape["ref"]) > 1.0

    # ------------------------------------------------------------------ critic input
    def critic_obs(self, s, a_prev, tape, ctx):
        """Privileged value input: state, reference error, ball command and sim context."""
        ref = tape["ref"]
        p, quat = s[:, 0:3], s[:, 3:7]
        R = quat_to_matrix(quat)
        to_body = lambda v: (R.transpose(-1, -2) @ v[..., None])[..., 0]  # noqa: E731
        family = torch.nn.functional.one_hot(tape["family"].long(), 4).float()
        return torch.cat((
            represent(s), ref[:, 13:13 + NJ] - s[:, 13:13 + NJ], ref[:, 13 + NJ:], a_prev,
            to_body(ref[:, 0:3] - p), -quat_to_matrix(ref[:, 3:7])[:, 2, :],
            to_body(tape["tpos"] - p), to_body(tape["tvel"]), -p,
            tape["tts"][:, None], torch.stack((tape["in_hold"], tape["idle"], tape["sign"]), -1), family, ctx,
        ), -1)

    def context(self):
        return self.sim.ctx

    # ------------------------------------------------------------------ metrics
    @torch.no_grad()
    def observe(self, s, tape, reward, info, terminated, truncated):
        """Accumulate strike statistics at the exact strike tick (clock at frame 60)."""
        m = self._m
        strike = (self.k == STRIKE_FRAME) & (self.hold == 0) & ~terminated
        fam = torch.nn.functional.one_hot(self.family, 4).float() * strike[:, None].float()
        pos, vel = info["racket_pos_err"], info["racket_vel_err"]
        normal = torch.rad2deg(torch.acos(info["racket_cos"].clamp(-1, 1)))
        m["strikes"] += fam.sum(0)
        m["pos"] += (fam * (pos < 0.075)[:, None]).sum(0)
        comp = (pos < 0.075) & (vel < 0.5) & (normal < 15.0)
        m["comp"] += (fam * comp[:, None]).sum(0)
        m["short_strikes"] += (fam * self.short[:, None]).sum(0)
        # Table: deepest point from the announcement to the strike tick, counted per strike.
        self._stroke_table = torch.maximum(self._stroke_table, info["table_depth"])
        m["table"] += (fam * (self._stroke_table > 0.0)[:, None]).sum(0)
        m["short_comp"] += (fam * (comp & self.short)[:, None]).sum(0)
        m["rush_strikes"] += (fam * self.rush[:, None]).sum(0)
        m["rush_comp"] += (fam * (comp & self.rush)[:, None]).sum(0)
        m["vb"] += (fam * ((pos < 0.095) & (info["racket_approach"] > 0.3))[:, None]).sum(0)
        m["pos_err"] += (fam * pos[:, None]).sum(0)
        m["vel_err"] += (fam * vel[:, None]).sum(0)
        m["normal_err"] += (fam * normal[:, None]).sum(0)
        m["return_err"] += (fam * info["return_err"][:, None]).sum(0)
        m["return_ok"] += (fam * (info["return_err"] < 0.3)[:, None]).sum(0)
        m["landing_err"] += (fam * info["landing_err"][:, None]).sum(0)
        m["landing_ok"] += (fam * (info["landing_err"] < 0.2)[:, None]).sum(0)
        m["face_rate"] += (fam * info["face_rate"][:, None]).sum(0)
        if "retime" in m and "retimed" in tape:  # strokes whose strike moved earlier / stayed / moved later
            moved = torch.stack((tape["retimed"] < 0, tape["retimed"] == 0, tape["retimed"] > 0), -1).float() * strike[:, None].float()
            m["retime"] += torch.stack(((moved).sum(0), (moved * comp[:, None]).sum(0), (moved * info["racket_along"][:, None]).sum(0),
                               (moved * info["landing_err"][:, None]).sum(0), (moved * pos[:, None]).sum(0)))
        m["falls"] += terminated.float().sum()
        m["resets"] += (terminated | truncated).float().sum()
        swinging = (tape["in_hold"] < 0.5) & (tape["idle"] < 0.5)
        m["torque"] += (info["torque_ratio"] >= 1.0).float().sum()
        m["torque_stroke"] += ((info["torque_ratio"] >= 1.0) & swinging).float().sum()
        m["stroke_ticks"] += swinging.float().sum()
        m["beyond"] += (info["range_excess"] > 0.002).float().sum()
        for k, v in info["terms"].items():
            m["terms"][k] = m["terms"].get(k, 0.0) + v.mean()
        m["steps"] = m.get("steps", 0) + 1

    def metrics(self):
        """Strike rates since the last call, overall and per family."""
        m = self._m
        n = m["strikes"].clamp_min(1)
        total = m["strikes"].sum().clamp_min(1)
        out = {
            "task/strikes": m["strikes"].sum(),
            "task/hit_rate": m["comp"].sum() / total,  # pos < 7.5 cm, vel < 0.5 m/s, normal < 15 deg at the strike tick
            "task/position_pass_rate": m["pos"].sum() / total,
            "task/virtual_hit_rate": m["vb"].sum() / total,
            "task/strike_pos_err_m": m["pos_err"].sum() / total,
            "task/strike_vel_err_mps": m["vel_err"].sum() / total,
            "task/strike_normal_err_deg": m["normal_err"].sum() / total,
            "task/return_err_mps": m["return_err"].sum() / total,  # outgoing ball velocity vs the commanded stroke's
            "task/return_within_0p3_mps": m["return_ok"].sum() / total,
            "task/landing_err_m": m["landing_err"].sum() / total,  # predicted landing vs the commanded stroke's landing
            "task/landing_within_0p2_m": m["landing_ok"].sum() / total,
            "task/face_rate_deg_s": math.degrees(1.0) * m["face_rate"].sum() / total,  # turning of the face direction at the strike tick
            "task/falls_per_step": m["falls"].sum() / max(1, m.get("steps", 0)) / self.N,
        }
        out["task/table_touch_rate"] = m["table"].sum() / total  # strokes whose blade, handle or hand dipped below the table top
        ticks = max(1, m.get("steps", 0)) * self.N
        out["task/torque_at_limit_tick_rate"] = m["torque"].sum() / ticks  # ticks whose command asked a motor for its limit or more
        out["task/torque_at_limit_stroke_tick_rate"] = m["torque_stroke"].sum() / m["stroke_ticks"].sum().clamp_min(1)
        out["task/joint_beyond_range_tick_rate"] = m["beyond"].sum() / ticks  # ticks with a joint over 2 mrad beyond its hard range
        out["task/short_notice_strikes"] = m["short_strikes"].sum()
        out["task/short_notice_hit_rate"] = m["short_comp"].sum() / m["short_strikes"].sum().clamp_min(1)
        out["task/rush_strikes"] = m["rush_strikes"].sum()
        out["task/rush_hit_rate"] = m["rush_comp"].sum() / m["rush_strikes"].sum().clamp_min(1)
        for f, name in enumerate(FAMILIES):
            out[f"{name}/hit_rate"] = m["comp"][f] / n[f]
            out[f"{name}/strike_pos_err_m"] = m["pos_err"][f] / n[f]
            out[f"{name}/return_err_mps"] = m["return_err"][f] / n[f]
            out[f"{name}/landing_err_m"] = m["landing_err"][f] / n[f]
            out[f"{name}/face_rate_deg_s"] = math.degrees(1.0) * m["face_rate"][f] / n[f]
            out[f"{name}/short_notice_strikes"] = m["short_strikes"][f].clone()
            out[f"{name}/short_notice_hit_rate"] = m["short_comp"][f] / m["short_strikes"][f].clamp_min(1)
            out[f"{name}/rush_hit_rate"] = m["rush_comp"][f] / m["rush_strikes"][f].clamp_min(1)
        if "retime" in m:  # TaskCfg.retime_probability: strike moved earlier / not at all / later
            rt = m["retime"]
            for j, name in enumerate(("earlier", "unmoved", "later")):
                c = rt[0, j].clamp_min(1)
                out[f"retime/{name}_strikes"] = rt[0, j].clone()
                out[f"retime/{name}_hit_rate"] = rt[1, j] / c
                out[f"retime/{name}_along_m"] = rt[2, j] / c  # racket - target along the commanded velocity at the strike tick
                out[f"retime/{name}_landing_err_m"] = rt[3, j] / c
                out[f"retime/{name}_strike_pos_err_m"] = rt[4, j] / c
            rt.zero_()
        steps = max(1, m.get("steps", 0))
        out.update({f"reward/{k}": v / steps for k, v in m["terms"].items()})
        for key in ("strikes", "pos", "comp", "vb", "pos_err", "vel_err", "normal_err", "short_strikes",
                    "short_comp", "rush_strikes", "rush_comp", "return_err", "return_ok", "landing_err", "landing_ok", "face_rate", "table", "falls", "resets",
                    "torque", "torque_stroke", "stroke_ticks", "beyond"):
            m[key].zero_()
        m["terms"], m["steps"] = {}, 0
        return out

    def state_dict(self):
        return dict(q0=self.q0)

    def load_state_dict(self, state):
        # Encoder offsets are per-environment randomization: keep them on a same-size resume,
        # redraw them (already done in __init__) when the environment count differs.
        if "q0" in state and state["q0"].shape == self.q0.shape:
            self.q0.copy_(state["q0"])
