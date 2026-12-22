#!/usr/bin/env python3
"""Receive policy (MOTION, planner wait, no ball) -> I -> HumanLike WALK_STAND in MuJoCo.

Native Runner pieces only: PpPolicy, PpTeleopEntry (kFromReceiveSeconds) and
PpHumanLikePolicy, through runner_transition_probe.cpp (--library). Reports the
torso pitch (positive forward; field metric asin(gravity_x) + waist pitch), foot
motion and settle time of the handover. Simulation evidence only.
"""
import argparse
import ctypes
import json
from pathlib import Path

import mujoco
import numpy as np
import validate_spin001_serve_mujoco as sim
from runner_sim_profile import apply_hope_contact_profile

ROOT = Path(__file__).resolve().parents[1]
HUMANLIKE = ROOT / "assets/a3_runtime/teleop_humanlike"
POLICIES = [
    ROOT / "models/foxglove_policies/model137000/ft48_137000/policy",
    ROOT / "models/foxglove_policies/model163000/ft128_163000/policy",
]


def run(lib, policy, motion_s, stand_s):
    ptr = np.ctypeslib.ndpointer(dtype=np.float64, flags="C_CONTIGUOUS")
    vp = ctypes.c_void_p
    lib.receive_create.argtypes = [ctypes.c_char_p, ctypes.c_char_p]
    lib.receive_create.restype = vp
    lib.receive_destroy.argtypes = [vp]
    lib.receive_rearm.argtypes = [vp, ctypes.c_int]
    lib.receive_stand_command.argtypes = [vp, ptr]
    lib.receive_delivered.argtypes = [vp, ptr, ctypes.c_int]
    lib.receive_step.argtypes = [vp, ctypes.c_uint, ptr, ctypes.c_int, ptr]
    lib.humanlike_create.argtypes = [ctypes.c_char_p]
    lib.humanlike_create.restype = vp
    lib.humanlike_destroy.argtypes = [vp]
    lib.probe_create_transitions.restype = vp
    lib.probe_destroy.argtypes = [vp]
    lib.probe_begin.argtypes = [vp, ptr, ptr, ctypes.c_double]
    lib.probe_apply.argtypes = [vp, ctypes.c_double, ptr]
    lib.probe_teleop_begin_from_receive.argtypes = [vp, ptr, ptr]
    lib.probe_teleop_step.argtypes = [vp, vp, ctypes.c_double, ptr, ptr, ptr]

    m, bindings = sim._compile_model(sim.DEFAULT_MODEL)
    apply_hope_contact_profile(m)
    qa, va, ac = np.array(bindings).T
    d = mujoco.MjData(m)
    q0, kp0, kd0 = sim._official_stand_vectors()
    stand = np.array([q0, q0 * 0, q0 * 0, kp0, kd0])
    rx = lib.receive_create(str(policy / "exported/policy.onnx").encode(), str(policy / "params/deploy.yaml").encode())
    hl = lib.humanlike_create(str(HUMANLIKE).encode())
    probe = lib.probe_create_transitions()
    if not rx or not hl or not probe:
        raise RuntimeError("native controller initialization failed")
    lib.receive_stand_command(rx, stand)  # the Runner's PD_STAND / teleop stand
    mujoco.mj_resetDataKeyframe(m, d, m.key("stand").id)
    d.qpos[:2] = [-0.45, -0.7625]
    d.qpos[qa] = stand[0]
    ball = m.jnt_qposadr[m.joint("gate3_ball_free_joint").id]
    d.qpos[ball:ball + 3] = [100, 0, -10]
    mujoco.mj_forward(m, d)
    pelvis = m.body("pelvis_link").id
    feet = [m.body("left_ankle_roll_Link").id, m.body("right_ankle_roll_Link").id]

    def plant(cmd, steps):
        for _ in range(steps):
            tau = cmd[3] * (cmd[0] - d.qpos[qa]) + cmd[4] * (cmd[1] - d.qvel[va]) + cmd[2]
            d.ctrl[ac] = np.clip(tau, m.actuator_ctrlrange[ac, 0], m.actuator_ctrlrange[ac, 1])
            mujoco.mj_step(m, d)

    def torso_pitch_deg():
        gx = -d.xmat[pelvis].reshape(3, 3)[2, 0]
        return float(np.degrees(np.arcsin(np.clip(gx, -1, 1)) + d.qpos[qa[2]]))

    try:
        cmd = stand.copy()
        for _ in range(100):  # PD_STAND 1 s
            plant(cmd, 10)
        lib.receive_rearm(rx, 0)
        target, before = stand.copy(), cmd.copy()
        for k in range(int(motion_s * 100)):  # MOTION: 50 Hz policy, 0.5 s entry
            if k % 2 == 0:
                state = np.concatenate([d.qpos[qa], d.qvel[va], d.xquat[pelvis], d.qvel[3:6], d.qpos[:3]])
                if lib.receive_step(rx, k // 2, state, int(k < 50), target) != 0:
                    raise RuntimeError("receive policy step failed")
            if k == 0:
                assert lib.probe_begin(probe, before, target, 0.5) == 0
            cmd = target.copy()
            assert lib.probe_apply(probe, k * .01, cmd) == 0
            lib.receive_delivered(rx, cmd, 1)
            plant(cmd, 10)
        torso_motion = torso_pitch_deg()
        assert lib.probe_teleop_begin_from_receive(probe, cmd.copy(), stand) == 0
        foot0 = [d.xpos[f][:2].copy() for f in feet]
        torso, foot_move, entry_s, fell = [], 0.0, None, False
        for k in range(int(stand_s / .002)):  # I: HumanLike at 500 Hz, zero velocity
            spatial = np.zeros(6)
            mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_BODY, pelvis, spatial, 1)
            state = np.r_[d.qpos[qa], d.qvel[va], d.xquat[pelvis], spatial[:3]]
            out = np.empty((5, 31))
            active = lib.probe_teleop_step(probe, hl, k * .002, state, np.zeros(3), out)
            if active < 0:
                raise RuntimeError("HumanLike entry rejected state")
            if active == 0 and entry_s is None:
                entry_s = k * .002
            plant(out, 2)
            torso.append(torso_pitch_deg())
            foot_move = max(foot_move, *(float(np.linalg.norm(d.xpos[f][:2] - f0)) for f, f0 in zip(feet, foot0)))
            if d.qpos[2] < 0.55:
                fell = True
                break
        torso = np.asarray(torso)
        final = float(torso[-500:].mean())
        off = np.nonzero(abs(torso - final) >= 1.0)[0]
        settle_s = 0.0 if off.size == 0 else float((off[-1] + 1) * .002)
    finally:
        lib.probe_destroy(probe)
        lib.humanlike_destroy(hl)
        lib.receive_destroy(rx)
    report = {
        "policy": policy.parent.name,
        "handover_s": lib.probe_teleop_from_receive_seconds(),
        "entry_done_s": entry_s,
        "torso_deg_motion": torso_motion,
        "torso_deg_min": float(torso.min()),
        "torso_deg_max": float(torso.max()),
        "torso_deg_final": final,
        "settle_s": settle_s,
        "foot_move_cm": 100 * foot_move,
        "fell": fell,
    }
    report["status"] = "PASS" if (not fell and report["torso_deg_min"] > -6 and report["torso_deg_max"] < 6
                                  and report["foot_move_cm"] < 3 and settle_s < 2.5) else "FAIL"
    return report


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--library", type=Path, required=True)
    p.add_argument("--policy-dir", type=Path, action="append")
    p.add_argument("--motion-seconds", type=float, default=6.0)
    p.add_argument("--stand-seconds", type=float, default=8.0)
    p.add_argument("--output", type=Path)
    args = p.parse_args()
    lib = ctypes.CDLL(str(args.library.resolve()))
    lib.probe_teleop_from_receive_seconds.restype = ctypes.c_double
    reports = [run(lib, policy, args.motion_seconds, args.stand_seconds) for policy in args.policy_dir or POLICIES]
    text = json.dumps(reports, indent=2)
    if args.output:
        args.output.write_text(text + "\n")
    print(text)
    raise SystemExit(0 if all(r["status"] == "PASS" for r in reports) else 1)
