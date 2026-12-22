"""CPU checks of the standalone SuperMimic core (no simulator, no GPU)."""

from pathlib import Path
import math
import sys

import pytest
import torch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from supermimic_hope.core import dynamics as D  # noqa: E402
from supermimic_hope.core.learners import CapturedUpdate, cosine_lr, gae_returns  # noqa: E402
from supermimic_hope.core.replay import Tape  # noqa: E402
from supermimic_hope.core.rotations import integrate_body_rate, quat_exp, quat_to_matrix  # noqa: E402
from supermimic_hope.core.task import PushForce, TaskCfg, _envelope, stance_turn_return_step, stance_turn_step  # noqa: E402
from supermimic_hope.core.tracking import soft_termination, termination_error  # noqa: E402


def random_state(n, seed=0):
    g = torch.Generator().manual_seed(seed)
    quat = torch.randn(n, 4, generator=g)
    quat = quat / quat.norm(dim=-1, keepdim=True)
    return D.pack(torch.randn(n, 3, generator=g), quat, torch.randn(n, 3, generator=g), torch.randn(n, 3, generator=g),
                  torch.randn(n, D.NJ, generator=g), torch.randn(n, D.NJ, generator=g))


def test_zero_prediction_is_constant_velocity_motion():
    f = D.Dynamics(ctx_dim=2, hidden=(16,))
    with torch.no_grad():
        f.net[-1].weight.zero_()
        f.net[-1].bias.zero_()
    s = random_state(8)
    nxt = f(s, torch.zeros(8, D.NJ), torch.zeros(8, 2))
    p, quat, v, w, q, qd = D.split(s)
    p2, quat2, v2, w2, q2, qd2 = D.split(nxt)
    torch.testing.assert_close(p2, p + v * 0.02, atol=1e-6, rtol=0)
    torch.testing.assert_close(q2, q + qd * 0.02, atol=1e-6, rtol=0)
    torch.testing.assert_close(v2, v, atol=1e-5, rtol=0)
    torch.testing.assert_close(qd2, qd)
    torch.testing.assert_close(quat2, integrate_body_rate(quat, w, 0.02), atol=1e-6, rtol=0)
    torch.testing.assert_close(quat2.norm(dim=-1), torch.ones(8), atol=1e-6, rtol=0)
    # The world angular velocity is preserved across the frame change.
    torch.testing.assert_close(quat_to_matrix(quat2) @ w2[..., None], quat_to_matrix(quat) @ w[..., None], atol=1e-5, rtol=0)


def test_representation_ignores_heading_and_xy():
    s = random_state(4)
    yaw = quat_exp(torch.tensor([[0.0, 0.0, 0.7]]).expand(4, -1))
    from supermimic_hope.core.rotations import quat_mul, rotate

    t = s.clone()
    t[:, 0:2] += 3.0
    t[:, 3:7] = quat_mul(yaw, s[:, 3:7])
    t[:, 7:10] = rotate(yaw, s[:, 7:10])
    torch.testing.assert_close(D.represent(t), D.represent(s), atol=1e-5, rtol=0)


def test_state_loss_is_zero_at_target_and_bryson_weighted():
    s = random_state(6)
    loss, _ = D.state_loss(s, s)
    assert float(loss) == 0.0
    t = s.clone()
    t[:, 0] += 0.01  # one root-position nominal on one of three axes
    loss, groups = D.state_loss(t, s)
    assert float(groups["root_pos"]) == pytest.approx(1e-4 / 3, rel=1e-3)
    assert float(loss) == pytest.approx((1e-4 / 3) * 3 / 0.01 ** 2 / (3 + 9 + 31 + 31), rel=1e-3)


def test_running_norm_matches_batch_statistics():
    norm = D.RunningNorm(5)
    x = torch.randn(4000, 5) * 3 + 2
    for chunk in x.split(500):
        norm.update(chunk)
    torch.testing.assert_close(norm.mean, x.mean(0), atol=1e-4, rtol=0)
    torch.testing.assert_close(norm.std, x.std(0, unbiased=False), atol=1e-3, rtol=0)


def test_adapter_envelope_hits_the_contact_deltas_and_vanishes_at_both_ends():
    T = torch.tensor([0.5])
    a, b, da, db = _envelope(torch.tensor([0.0]), T)
    assert (float(a), float(b), float(da), float(db)) == pytest.approx((1.0, 0.0, 0.0, 1.0))
    for t in (-0.5, -0.7, 1.0, 1.3):
        assert all(float(x) == 0.0 for x in _envelope(torch.tensor([t]), T))
    # value and slope are consistent: da is the derivative of a
    t = torch.tensor([-0.2], requires_grad=True)
    a, b, da, db = _envelope(t, T)
    assert float(torch.autograd.grad(a, t, retain_graph=True)[0]) == pytest.approx(float(da), rel=1e-4)
    assert float(torch.autograd.grad(b, t)[0]) == pytest.approx(float(db), rel=1e-4)


def test_termination_thresholds_match_the_paper():
    ref = random_state(3)
    ref[:, 3:7] = torch.tensor([1.0, 0.0, 0.0, 0.0])
    s = ref.clone()
    assert float(termination_error(s, ref).max()) == 0.0
    s[0, 2] += 0.25  # height deviation at the threshold
    s[1, 3:7] = quat_exp(torch.tensor([[math.radians(78.5), 0.0, 0.0]]))  # tilt: |cos - 1| = 0.8
    err = termination_error(s, ref)
    assert float(err[0]) == pytest.approx(1.0, abs=1e-5) and float(err[1]) == pytest.approx(1.0, abs=5e-3)
    assert float(soft_termination(s, ref)[2]) < 1e-6 and float(soft_termination(s, ref)[0]) == pytest.approx(0.5, abs=1e-3)


def test_tape_windows_stay_inside_one_episode_and_history_is_clamped():
    N, T = 6, 40
    tape = Tape(T, N, "cpu")
    for t in range(55):  # wraps the ring
        done = torch.tensor([(t + 1) % (7 + e) == 0 for e in range(N)])
        tape.add(dict(frame=torch.full((N, 2), float(t)), stamp=torch.full((N,), float(t))), done)
    torch.manual_seed(0)
    out = tape.sample(64, 5, history=3)
    assert (out["episode"][:, 0] == out["episode"][:, -1]).all()
    assert (out["stamp"][:, 1:] - out["stamp"][:, :-1] == 1).all()
    start = out["stamp"][:, 0]
    since = out["since"][:, 0].float()
    hist = out["history"][:, :, 0]  # oldest first
    for k in range(3):
        back = torch.minimum(torch.full_like(since, 3.0 - k), since)
        back = torch.minimum(back, start - (55 - T))  # never before the oldest stored step
        torch.testing.assert_close(hist[:, k], start - back)


def test_gae_with_soft_done_and_cosine_schedule():
    values = torch.zeros(3, 2)
    rewards = torch.ones(3, 2)
    dones = torch.zeros(3, 2)
    dones[1, 0] = 1.0
    ret = gae_returns(values, torch.full((2,), 10.0), rewards, dones, gamma=0.5, lam=1.0)
    assert ret[:, 1].tolist() == pytest.approx([1 + 0.5 * (1 + 0.5 * (1 + 5.0)), 1 + 0.5 * 6.0, 6.0])
    assert ret[:, 0].tolist() == pytest.approx([1.5, 1.0, 6.0])  # nothing after the done step leaks back
    assert cosine_lr(1.0, 0) == pytest.approx(1.0) and cosine_lr(1.0, 250_000) == pytest.approx(0.03)
    assert cosine_lr(1.0, 125_000) == pytest.approx(0.515, abs=1e-3)


def test_captured_update_runs_eagerly_on_cpu():
    calls = []
    update = CapturedUpdate(lambda b: calls.append(b["x"].sum()) or {"y": b["tape"]["z"] * 2})
    out = update(dict(x=torch.ones(3), tape=dict(z=torch.ones(2))))
    assert len(calls) == 1 and out["y"].tolist() == [2.0, 2.0]


def test_hitting_check_flags_only_real_regressions():
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
    from check_hitting import ERRORS, RATES, compare

    base = {k: 0.5 for k in RATES} | {k: 1.0 for k in ERRORS} | {"task/falls_per_step": 0.0}
    assert all(ok for *_, ok in compare(dict(base), base))
    better = dict(base) | {"task/hit_rate": 0.9, "task/strike_pos_err_m": 0.5}
    assert all(ok for *_, ok in compare(better, base))
    within = dict(base) | {"step_forehand/hit_rate": 0.46}
    assert all(ok for *_, ok in compare(within, base, tol=0.05))
    for change in ({"step_forehand/hit_rate": 0.44}, {"task/strike_vel_err_mps": 1.2}, {"task/falls_per_step": 1e-4}):
        failed = [k for k, _, _, ok in compare(dict(base) | change, base, tol=0.05) if not ok]
        assert failed == list(change)


def test_posture_terms_see_a_short_step_and_a_crouch_that_the_paper_kernels_ignore():
    from supermimic_hope.core.tracking import tracking_terms

    n, bodies = 3, 5
    pos = torch.zeros(n, bodies, 3)
    pos[:, :, 0] = torch.arange(bodies).float() * 0.1
    pos[:, 0, 2] = 1.0
    rot = torch.eye(3).expand(n, bodies, 3, 3).clone()
    zero = torch.zeros(n, bodies, 3)
    state = torch.zeros(n, 75)
    state[:, 2], state[:, 3] = 1.0, 1.0
    ref = state.clone()
    track, feet = torch.arange(bodies), torch.tensor([3, 4])
    same = tracking_terms(state, (pos, rot, zero, zero), ref, (pos, rot, zero, zero), track, feet)
    assert all(torch.allclose(v, torch.ones(n)) for v in same.values())
    short = pos.clone()
    short[:, 3, 1] += 0.07  # one foot 7 cm from where the teacher puts it
    out = tracking_terms(state, (short, rot, zero, zero), ref, (pos, rot, zero, zero), track, feet)
    assert out["body_pos"][0] > 0.98 and out["feet_pos"][0] < 0.6
    low_state, low = state.clone(), pos.clone()
    low_state[:, 2] -= 0.03
    low[:, 0, 2] -= 0.03  # pelvis 3 cm below the teacher
    out = tracking_terms(low_state, (low, rot, zero, zero), ref, (pos, rot, zero, zero), track, feet)
    assert out["root_pos"][0] > 0.98 and out["root_height"][0] < 0.6
    scuff = pos.clone()
    scuff[:, 3, 2] -= 0.02  # one foot 2 cm below the teacher's lift
    out = tracking_terms(state, (scuff, rot, zero, zero), ref, (pos, rot, zero, zero), track, feet)
    assert out["feet_pos"][0] > 0.9 and out["feet_height"][0] < 0.75
    assert set(tracking_terms(state, (pos, rot, zero, zero), ref, (pos, rot, zero, zero), track)) == {
        "root_pos", "root_ori", "body_pos", "body_ori", "body_lin_vel", "body_ang_vel"}


def test_entry_handoff_is_the_runner_crossfade_and_scales_the_policy_authority():
    from types import SimpleNamespace

    from supermimic_hope import a3
    from supermimic_hope.core.task import FourStrokeTask, handoff_weight, stand_gains

    # smootherstep weight of the stand controller: 1 at entry, 0 from the end on, 0.5 halfway
    w = handoff_weight(torch.tensor([0.0, 1.5, 3.0, 9.0]), 3.0)
    assert torch.allclose(w, torch.tensor([1.0, 0.5, 0.0, 0.0]), atol=1e-6)
    kp_s, kd_s = (torch.tensor(v) for v in stand_gains())
    assert kp_s[a3.JOINTS.index("left_knee_joint")] == 2000 and kd_s[a3.JOINTS.index("right_hip_roll_joint")] == 7
    task = SimpleNamespace(stand_kp=kp_s, stand_kd=kd_s)
    torch.manual_seed(0)
    B, NJ = 5, a3.NJ
    s = torch.randn(B, 13 + 2 * NJ) * 0.2
    q, qd = s[:, 13:13 + NJ], s[:, 13 + NJ:]
    q0, q_exec = torch.randn(B, NJ) * 0.1, torch.randn(B, NJ) * 0.3
    kp, kd = torch.tensor(a3.KP, dtype=torch.float32).expand(B, NJ) * 1.1, torch.tensor(a3.KD, dtype=torch.float32).expand(B, NJ) * 0.9
    h = torch.tensor([0.0, 0.2, 0.5, 0.9, 1.0])
    q_exec = q_exec.requires_grad_(True)
    q_model, q_pd, kp_pd, kd_pd = FourStrokeTask.handoff(task, s, q_exec, dict(handoff=h, q0=q0), kp, kd)
    # no handoff: the policy command and gains untouched; full stand weight: the stand command
    assert torch.equal(q_model[0], q_exec[0]) and torch.allclose(kp_pd[0], kp[0]) and torch.allclose(q_pd[0], q_exec[0])
    assert torch.allclose(q_pd[4], q0[4], atol=1e-6) and torch.allclose(kp_pd[4], kp_s) and torch.allclose(kd_pd[4], kd_s)
    # the executed PD equals the cross-fade of the two torque laws ...
    crossfade = h[:, None] * (kp_s * (q0 - q) - kd_s * qd) + (1 - h[:, None]) * (kp * (q_exec - q) - kd * qd)
    assert torch.allclose(kp_pd * (q_pd - q) - kd_pd * qd, crossfade, atol=1e-3)
    # ... and so does the model target under the policy gains
    assert torch.allclose(kp * (q_model - q) - kd * qd, crossfade, atol=1e-3)
    # the policy's authority over the model target is 1 - h
    grad = torch.autograd.grad(q_model.sum(), q_exec)[0]
    assert torch.allclose(grad, (1 - h)[:, None].expand(B, NJ), atol=1e-6)


def test_landing_reward_model_matches_a_fine_integration_and_the_paddle_model():
    import numpy as np

    from supermimic_hope.core.task import flight_landing, paddle_contact

    # the paddle model on a flat hit: the ball leaves faster than the racket, along its normal, with topspin kept
    v_in, v_r = torch.tensor([[-1.3, 0.0, -2.8]]), torch.tensor([[1.6, 0.1, 1.45]])
    n, spin = v_r / v_r.norm(), torch.tensor([[0.0, -60.0, 0.0]])
    v_out, w_out = paddle_contact(v_in, v_r, n, spin, with_spin=True)
    assert 4.0 < float(v_out.norm()) < 6.5 and float(v_out[0, 0]) > 3.0 and float(v_out[0, 2]) > 2.0
    assert torch.allclose(paddle_contact(v_in, v_r, -n, spin), v_out, atol=1e-6)  # either face of the blade
    # the landing against a 0.2 ms integration of the same flight model
    p0 = torch.tensor([[0.58, -0.3, 1.06]])
    quick = flight_landing(p0, v_out, w_out)[0].numpy()
    p, v, w = p0[0].double().numpy(), v_out[0].double().numpy(), w_out[0].double().numpy()
    while not (p[2] <= 0.78 and v[2] < 0):
        a = np.array([0, 0, -9.81]) - 0.12453915600992894 * np.linalg.norm(v) * v + 0.00379260504480258 * np.cross(w, v)
        p, v = p + v * 2e-4, v + a * 2e-4
    assert np.linalg.norm(quick - p[:2]) < 0.015
    assert 1.9 < quick[0] < 3.3  # beyond the net (1.87 m from the station) for a stroke of this kind
    # a face turned 5 degrees sideways moves the landing by a few tens of centimetres, and the gradient sees it
    yaw = torch.tensor(0.0, requires_grad=True)
    c, s_ = torch.cos(yaw), torch.sin(yaw)
    rot = torch.stack((torch.stack((c, -s_, torch.zeros(()))), torch.stack((s_, c, torch.zeros(()))), torch.tensor([0.0, 0.0, 1.0])))
    v2, w2 = paddle_contact(v_in, v_r, n @ rot.T, spin, with_spin=True)
    y = flight_landing(p0, v2, w2)[0, 1]
    (grad,) = torch.autograd.grad(y, yaw)
    assert 0.03 < abs(float(grad)) * math.radians(1.0) < 0.12  # 3-12 cm per degree


def test_direct_stroke_reference_is_a_smooth_hold_strike_hold_path():
    """The reference of an extra (Supergate) question: rest at HOLD when it is announced, the row's strike
    pose with its strike velocity at the strike, rest at HOLD again after the recovery, and a velocity that
    is the derivative of the position in between. A joint whose pose is near its command limit goes ahead of
    the cubic (``extra_front_load``): same start, same pose and velocity at the strike, more of the way at half
    time."""
    from types import SimpleNamespace

    from supermimic_hope.core.task import RIGHT_ARM, FourStrokeTask, TaskCfg

    torch.manual_seed(0)
    hold = torch.zeros(75)
    hold[2], hold[3], hold[13:44] = 1.0, 1.0, torch.randn(31) * 0.1
    offset, speed = torch.randn(2, 31) * 0.3, torch.randn(2, 31) * 3.0
    roll = RIGHT_ARM[1]  # row 8 raises the shoulder roll 1.6 rad, to 0.28 rad from a limit at -2.48
    offset[1, roll], speed[1, roll] = -2.20 - hold[13 + roll], 0.0
    lo = torch.full((31,), -9.0)
    lo[roll] = -2.48
    task = SimpleNamespace(hold_ref=hold, extra=torch.tensor([7, 8]), extra_q=offset, extra_dq=speed, dt=0.02,
                           cfg=TaskCfg(), soft_lo=lo, soft_hi=torch.full((31,), 9.0))
    task.extra_front = FourStrokeTask._front_load(task, offset)
    assert task.extra_front[1, roll] > 1.0 and task.extra_front.count_nonzero() == 1  # that joint of that row only
    row = torch.tensor([7, 8, 8])
    task.notice = torch.tensor([0.30, 0.24, 0.40])
    at = lambda r: FourStrokeTask._direct(task, row, torch.as_tensor(r, dtype=torch.float32).expand(3).clone())  # noqa: E731
    start = FourStrokeTask._direct(task, row, task.notice.clone())
    assert torch.allclose(start, hold.expand(3, 75), atol=1e-6)
    strike = at(0.0)
    assert torch.allclose(strike[:, 13:44], hold[13:44] + offset[[0, 1, 1]], atol=1e-6)
    assert torch.allclose(strike[:, 44:], speed[[0, 1, 1]], atol=1e-5)
    assert torch.allclose(strike[:, :13], hold[:13].expand(3, 13))  # root stays at HOLD
    assert torch.allclose(at(-task.cfg.extra_recovery_s), hold.expand(3, 75), atol=1e-6)
    assert torch.allclose(at(-1.5), hold.expand(3, 75), atol=1e-6)
    for r in (0.15, 0.05, -0.1, -0.4):
        numeric = (at(r - 1e-3)[:, 13:44] - at(r + 1e-3)[:, 13:44]) / 2e-3  # r counts down
        assert torch.allclose(at(r)[:, 44:], numeric, atol=2e-2)
    half = at(0.20)[2, 13:44] - hold[13:44]  # the row with 0.40 s of notice, half way
    assert 0.70 < half[roll] / offset[1, roll] < 0.85  # the cubic has half of the way here
    task.extra_front = torch.zeros_like(offset)
    plain = at(0.20)[2, 13:44] - hold[13:44]
    assert torch.allclose(plain[roll] / offset[1, roll], torch.tensor(0.5), atol=1e-5)
    others = torch.arange(31) != roll
    assert torch.allclose(half[others], plain[others], atol=1e-6)  # the other joints keep the cubic


def test_direct_stroke_starts_from_the_ready_pose_of_a_prepared_side():
    """``prepare_probability``: a direct stroke whose side was prepared starts at rest in the ready pose (HOLD plus the
    side's offset, by how far the prepare got), strikes exactly as the unprepared stroke does and recovers to HOLD; the
    velocity is the derivative of the position on the way; a stroke that was not prepared is unchanged."""
    from types import SimpleNamespace

    from supermimic_hope.core.task import FourStrokeTask, TaskCfg

    torch.manual_seed(0)
    hold = torch.zeros(75)
    hold[2], hold[3], hold[13:44] = 1.0, 1.0, torch.randn(31) * 0.1
    offset, speed = torch.randn(2, 31) * 0.3, torch.randn(2, 31) * 3.0
    task = SimpleNamespace(hold_ref=hold, extra=torch.tensor([7, 8]), extra_q=offset, extra_dq=speed, dt=0.02,
                           cfg=TaskCfg(), soft_lo=torch.full((31,), -9.0), soft_hi=torch.full((31,), 9.0),
                           extra_front=torch.zeros_like(offset))
    row = torch.tensor([7, 8, 8])
    task.notice = torch.tensor([0.30, 0.24, 0.40])
    at = lambda r: FourStrokeTask._direct(task, row, torch.as_tensor(r, dtype=torch.float32).expand(3).clone())  # noqa: E731
    plain = {r: at(r) for r in (0.15, 0.0, -0.2)}
    task._prepare, task.prep_q = True, torch.randn(2, 31) * 0.2
    task.prep_side, task.prep_level = torch.tensor([0, 1, 1]), torch.tensor([1.0, 0.5, 0.0])
    start = FourStrokeTask._direct(task, row, task.notice.clone())
    ready = hold[13:44] + torch.tensor([1.0, 0.5, 0.0])[:, None] * task.prep_q[task.prep_side]  # smoothstep(0.5) = 0.5
    assert torch.allclose(start[:, 13:44], ready, atol=1e-6) and torch.allclose(start[:, 44:], torch.zeros(3, 31), atol=1e-6)
    assert torch.allclose(task._ready_share[:, 0], torch.tensor([1.0, 0.5, 0.0]), atol=1e-6)
    for r in (0.0, -0.2):  # the strike and the recovery are the unprepared stroke's
        assert torch.allclose(at(r), plain[r], atol=1e-6)
    assert torch.allclose(at(0.15)[2], plain[0.15][2], atol=1e-6)  # not prepared: unchanged
    assert not torch.allclose(at(0.15)[0], plain[0.15][0], atol=1e-3)
    for r in (0.2, 0.1, 0.03):
        numeric = (at(r - 1e-3)[:, 13:44] - at(r + 1e-3)[:, 13:44]) / 2e-3  # r counts down
        assert torch.allclose(at(r)[:, 44:], numeric, atol=2e-2)


def test_direct_stroke_cruises_through_the_strike():
    """With ``extra_cruise_s`` the reference of a direct stroke has the strike joint velocity from that long before
    the strike until that long after it (strike pose -+ velocity x time, no acceleration), still starts at rest at
    HOLD and is back there after the recovery. A side whose cruise is 0 keeps the cubic."""
    from types import SimpleNamespace

    from supermimic_hope.core.task import FourStrokeTask, TaskCfg

    torch.manual_seed(1)
    hold = torch.zeros(75)
    hold[2], hold[3], hold[13:44] = 1.0, 1.0, torch.randn(31) * 0.1
    offset, speed = torch.randn(2, 31) * 0.3, torch.randn(2, 31) * 3.0
    task = SimpleNamespace(hold_ref=hold, extra=torch.tensor([7, 8]), extra_q=offset, extra_dq=speed, dt=0.02, cfg=TaskCfg(),
                           soft_lo=torch.full((31,), -9.0), soft_hi=torch.full((31,), 9.0), extra_front=torch.zeros_like(offset))
    row, task.notice, task.family = torch.tensor([7, 8, 8]), torch.tensor([0.30, 0.40, 0.40]), torch.tensor([0, 0, 1])
    at = lambda r: FourStrokeTask._direct(task, row, torch.as_tensor(r, dtype=torch.float32).expand(3).clone())  # noqa: E731
    cubic = {r: at(r) for r in (0.2, 0.03, 0.0, -0.03, -0.3)}
    task.cfg.extra_cruise_s = (0.04, 0.0)
    pose, rate = hold[13:44] + offset[[0, 1, 1]], speed[[0, 1, 1]]
    assert torch.allclose(FourStrokeTask._direct(task, row, task.notice.clone()), hold.expand(3, 75), atol=1e-6)
    for r in (0.04, 0.02, 0.0, -0.02, -0.04):  # the cruise of the forehand rows
        x = at(r)
        assert torch.allclose(x[:2, 13:44], (pose - r * rate)[:2], atol=1e-5)
        assert torch.allclose(x[:2, 44:], rate[:2], atol=1e-4)
    for r, x in cubic.items():  # the backhand row is the cubic it was
        assert torch.allclose(at(r)[2], x[2], atol=1e-6)
    assert not torch.allclose(at(0.2)[1], cubic[0.2][1], atol=1e-3)
    for r in (0.25, 0.15, 0.06, 0.041, 0.039, -0.041, -0.1, -0.4):  # velocity = derivative, also across the joins
        numeric = (at(r - 1e-3)[:, 13:44] - at(r + 1e-3)[:, 13:44]) / 2e-3  # r counts down
        assert torch.allclose(at(r)[:, 44:], numeric, atol=3e-2)
    for r in (0.0401, -0.0401):  # no acceleration where the cruise begins and ends
        change = (at(r - 2e-3)[:2, 44:] - at(r + 2e-3)[:2, 44:]).abs().max()
        assert change < 0.02 * rate.abs().max()
    assert torch.allclose(at(-task.cfg.extra_recovery_s), hold.expand(3, 75), atol=1e-5)
    assert torch.allclose(at(-1.5), hold.expand(3, 75), atol=1e-5)
    assert torch.allclose(at(0.2)[:, :13], hold[:13].expand(3, 13))  # root stays at HOLD


def test_direct_stroke_cruise_takes_the_strike_acceleration_and_can_leave_the_steps_alone():
    """With ``extra_ddq`` (a bank's ``strike_ddq``) the cruise is strike pose + rate t + acceleration t^2 / 2, the
    quintics meet it in position, velocity and acceleration, and the stroke still starts and ends at rest at HOLD.
    ``extra_cruise_step`` = 0 keeps the cubic for the step strokes."""
    from types import SimpleNamespace

    from supermimic_hope.core.task import FourStrokeTask, TaskCfg

    torch.manual_seed(2)
    hold = torch.zeros(75)
    hold[2], hold[3], hold[13:44] = 1.0, 1.0, torch.randn(31) * 0.1
    offset, speed, acc = torch.randn(2, 31) * 0.3, torch.randn(2, 31) * 3.0, torch.randn(2, 31) * 15.0
    task = SimpleNamespace(hold_ref=hold, extra=torch.tensor([7, 8]), extra_q=offset, extra_dq=speed, dt=0.02, cfg=TaskCfg(),
                           soft_lo=torch.full((31,), -9.0), soft_hi=torch.full((31,), 9.0), extra_front=torch.zeros_like(offset))
    row, task.notice, task.family = torch.tensor([7, 8, 8]), torch.tensor([0.30, 0.40, 0.40]), torch.tensor([1, 1, 3])
    at = lambda r: FourStrokeTask._direct(task, row, torch.as_tensor(r, dtype=torch.float32).expand(3).clone())  # noqa: E731
    cubic = {r: at(r) for r in (0.2, 0.03, 0.0, -0.03, -0.3)}
    task.cfg.extra_cruise_s, task.cfg.extra_cruise_step = (0.0, 0.04), 0.0
    plain = {r: at(r) for r in (0.2, 0.03, 0.0, -0.03, -0.3)}
    task.extra_ddq = acc
    pose, rate, bend = hold[13:44] + offset[[0, 1]], speed[[0, 1]], acc[[0, 1]]
    assert torch.allclose(FourStrokeTask._direct(task, row, task.notice.clone()), hold.expand(3, 75), atol=1e-5)
    for r in (0.04, 0.02, 0.0, -0.02, -0.04):  # the cruise of the stand backhand rows
        x = at(r)
        assert torch.allclose(x[:2, 13:44], pose - r * rate + 0.5 * r * r * bend, atol=1e-5)
        assert torch.allclose(x[:2, 44:], rate - r * bend, atol=1e-4)
    for r, x in cubic.items():  # the step row keeps the cubic, with or without the acceleration
        assert torch.allclose(at(r)[2], x[2], atol=1e-6) and torch.allclose(plain[r][2], x[2], atol=1e-6)
    assert not torch.allclose(at(0.2)[0], plain[0.2][0], atol=1e-3)  # the approach differs from the cruise without it
    for r in (0.25, 0.15, 0.06, 0.041, 0.039, -0.041, -0.1, -0.4):  # velocity = derivative, also across the joins
        numeric = (at(r - 1e-3)[:, 13:44] - at(r + 1e-3)[:, 13:44]) / 2e-3  # r counts down
        assert torch.allclose(at(r)[:, 44:], numeric, atol=3e-2)
    h = 1e-4
    for r in (0.04 + 3 * h, -0.04 - 3 * h):  # just outside the cruise the quintics have the bank's acceleration (up to 27 here)
        got = (at(r - h)[:2, 44:] - at(r + h)[:2, 44:]) / (2 * h)
        assert (got - bend).abs().max() < 2.0
    assert torch.allclose(at(-task.cfg.extra_recovery_s), hold.expand(3, 75), atol=1e-5)
    assert torch.allclose(at(-1.5), hold.expand(3, 75), atol=1e-5)


def test_direct_stroke_cruise_taper_and_brake():
    """``extra_cruise_taper``: the strike acceleration is full at the strike and gone where the cruise ends (velocity
    and position follow its integrals); ``extra_cruise_brake``: the recovery joins the cruise at the same velocity,
    carries on less far past it and is back at HOLD at the same time."""
    from types import SimpleNamespace

    from supermimic_hope.core.task import FourStrokeTask, TaskCfg

    torch.manual_seed(3)
    hold = torch.zeros(75)
    hold[2], hold[3], hold[13:44] = 1.0, 1.0, torch.randn(31) * 0.1
    offset, speed, acc = torch.randn(2, 31) * 0.3, torch.randn(2, 31) * 3.0, torch.randn(2, 31) * 15.0
    task = SimpleNamespace(hold_ref=hold, extra=torch.tensor([7, 8]), extra_q=offset, extra_dq=speed, extra_ddq=acc, dt=0.02, cfg=TaskCfg(),
                           soft_lo=torch.full((31,), -9.0), soft_hi=torch.full((31,), 9.0), extra_front=torch.zeros_like(offset))
    row, task.notice, task.family = torch.tensor([7, 8]), torch.tensor([0.30, 0.40]), torch.tensor([1, 1])
    at = lambda r: FourStrokeTask._direct(task, row, torch.as_tensor(r, dtype=torch.float32).expand(2).clone())  # noqa: E731
    task.cfg.extra_cruise_s, tc = (0.0, 0.04), 0.04
    task.cfg.extra_cruise_taper = True
    pose, h = hold[13:44] + offset, 1e-4
    for r in (0.04, 0.03, 0.01, 0.0, -0.02, -0.04):
        x = -r / tc
        want_q = pose - r * speed + acc * tc * tc * (0.5 * x * x - x ** 6 / 15 + x ** 10 / 90)
        want_v = speed + acc * tc * (x - 0.4 * x ** 5 + x ** 9 / 9)
        assert torch.allclose(at(r)[:, 13:44], want_q, atol=1e-5) and torch.allclose(at(r)[:, 44:], want_v, atol=1e-4)
    assert torch.allclose((at(-h)[:, 44:] - at(h)[:, 44:]) / (2 * h), acc, atol=0.3)  # the bank's acceleration at the strike
    for r in (0.04 + 3 * h, 0.04 - 3 * h, -0.04 + 3 * h, -0.04 - 3 * h):  # and none where the cruise begins and ends
        assert ((at(r - h)[:, 44:] - at(r + h)[:, 44:]) / (2 * h)).abs().max() < 2.5
    task.cfg.extra_cruise_brake = 1.0
    assert torch.allclose(at(-0.04 - 1e-5)[:, 44:], at(-0.04 + 1e-5)[:, 44:], atol=2e-2)  # same velocity across the join
    for r in (0.25, 0.06, 0.041, 0.02, -0.02, -0.041, -0.1, -0.3, -0.5):  # velocity = derivative everywhere
        numeric = (at(r - 1e-3)[:, 13:44] - at(r + 1e-3)[:, 13:44]) / 2e-3
        assert torch.allclose(at(r)[:, 44:], numeric, atol=5e-2)
    # a stroke whose strike pose is HOLD and that has no strike acceleration: all it does after the cruise is brake
    still = SimpleNamespace(hold_ref=hold, extra=torch.tensor([7, 8]), extra_q=torch.zeros_like(offset), extra_dq=speed, dt=0.02, cfg=task.cfg,
                            soft_lo=task.soft_lo, soft_hi=task.soft_hi, extra_front=torch.zeros_like(offset), notice=task.notice, family=task.family)
    travel = {}
    for c in (0.0, 1.0):
        task.cfg.extra_cruise_brake = c
        grid = torch.stack([FourStrokeTask._direct(still, row, torch.full((2,), -0.04 - 0.004 * k))[:, 13:44] for k in range(141)])
        travel[c] = ((grid - grid[0]) * torch.sign(speed)).amax(0)
    u = torch.linspace(0, 1, 2001)
    reach = lambda c: ((u - 6 * u ** 3 + 8 * u ** 4 - 3 * u ** 5) * 0.56 / (1 + c) - 0.04 * u ** 3 * (10 - 15 * u + 6 * u * u)).max()  # noqa: E731
    assert torch.allclose(travel[0.0], reach(0.0) * speed.abs(), rtol=0.02, atol=1e-3)  # 0.103 s x the speed
    assert torch.allclose(travel[1.0], reach(1.0) * speed.abs(), rtol=0.02, atol=1e-3)  # 0.049 s x the speed with a brake of 1
    assert reach(1.0) < 0.5 * reach(0.0)
    task.cfg.extra_cruise_brake = 1.0
    assert torch.allclose(at(-task.cfg.extra_recovery_s), hold.expand(2, 75), atol=1e-5)
    assert torch.allclose(at(task.notice.max().item()), hold.expand(2, 75)[:, :], atol=0.6)  # (row 0 is announced later)
    assert torch.allclose(FourStrokeTask._direct(task, row, task.notice.clone()), hold.expand(2, 75), atol=1e-5)


def test_mocap_dropout_freezes_the_base_pose_in_the_frame_and_nothing_else():
    """During a dropout the Runner holds the last mocap base pose: gravity, heading, base position and the
    target relative to the base come from the held pose; gyro, joints and the strike clock stay live."""
    from types import SimpleNamespace

    from supermimic_hope.core.task import FourStrokeTask, TaskCfg

    live, held = random_state(2, seed=1), random_state(2, seed=2)
    task = SimpleNamespace(cfg=TaskCfg(), active=torch.ones(31), _mocap_noise=torch.zeros(3), _mocap_rpy_noise=torch.zeros(3))
    tape = dict(mocap_bias=torch.zeros(2, 3), mocap_rpy=torch.zeros(2, 3), obs_tpos=torch.tensor([[0.5, -0.3, 1.0]] * 2),
                obs_tvel=torch.ones(2, 3), tts=torch.tensor([0.3, 0.3]), idle=torch.zeros(2), q0=torch.zeros(2, 31),
                mocap_hold=torch.tensor([1.0, 0.0]), mocap_pose=held[:, :7])
    a_prev = torch.zeros(2, 31)
    out = FourStrokeTask.frame(task, live, a_prev, tape, noise=False)
    from_live = FourStrokeTask.frame(task, live, a_prev, dict(tape, mocap_hold=torch.zeros(2)), noise=False)
    swapped = live.clone()
    swapped[:, :7] = held[:, :7]
    from_held = FourStrokeTask.frame(task, swapped, a_prev, dict(tape, mocap_hold=torch.zeros(2)), noise=False)
    assert torch.equal(out[1], from_live[1])  # no dropout: the live pose
    assert torch.equal(out[0], from_held[0])  # dropout: exactly the frame of the held pose with the live rest
    assert torch.equal(out[0, :96], from_live[0, :96])  # gyro, joints, joint velocities, last action are live
    assert not torch.allclose(out[0, 96:106], from_live[0, 96:106])  # gravity, heading, base xy, relative target
    assert torch.equal(out[0, 106:], from_live[0, 106:])  # commanded velocity and clock


def test_state_age_shows_older_gyro_and_joints_and_nothing_else():
    """TaskCfg.state_age_s: the frame carries gyro, joint positions and joint velocities of some ms before the tick; base
    pose, last action, target and clock stay live. Off, the tape has no entry. An imagined step takes them from between
    its own two states, and the simulator's aged state is linear between its kept physics steps."""
    from types import SimpleNamespace

    from supermimic_hope.core.sim import WarpSim
    from supermimic_hope.core.task import FourStrokeTask, TaskCfg

    live, old = random_state(2, seed=1), random_state(2, seed=2)
    task = SimpleNamespace(cfg=TaskCfg(), active=torch.ones(31), _mocap_noise=torch.zeros(3), _mocap_rpy_noise=torch.zeros(3), dt=0.02)
    tape = dict(mocap_bias=torch.zeros(2, 3), mocap_rpy=torch.zeros(2, 3), obs_tpos=torch.tensor([[0.5, -0.3, 1.0]] * 2),
                obs_tvel=torch.ones(2, 3), tts=torch.tensor([0.3, 0.3]), idle=torch.zeros(2), q0=torch.zeros(2, 31),
                mocap_hold=torch.zeros(2), mocap_pose=live[:, :7])
    a_prev = torch.ones(2, 31)
    pick = lambda x: torch.cat((x[:, 10:13], x[:, 13:]), -1)  # noqa: E731
    from_live = FourStrokeTask.frame(task, live, a_prev, tape, noise=False)
    out = FourStrokeTask.frame(task, live, a_prev, dict(tape, state_late=pick(old), state_age=torch.tensor([0.01, 0.01])), noise=False)
    swapped = live.clone()
    swapped[:, 10:] = old[:, 10:]
    from_old = FourStrokeTask.frame(task, swapped, a_prev, tape, noise=False)
    assert torch.equal(out[:, :65], from_old[:, :65]) and not torch.allclose(out[:, :65], from_live[:, :65])  # gyro, q, qd
    assert torch.equal(out[:, 65:], from_live[:, 65:])  # last action, gravity, heading, base, target, clock: live
    # off: no entry
    assert FourStrokeTask._state_late(SimpleNamespace(cfg=TaskCfg())) == {}
    # an imagined step: linear between the state and the one a tick before
    between = FourStrokeTask.state_between(task, old, live, torch.tensor([0.0, 0.005]))
    assert torch.allclose(between[0], pick(live)[0]) and torch.allclose(between[1], 0.75 * pick(live)[1] + 0.25 * pick(old)[1])
    # the simulator's kept physics steps: newest at age 0, the step 5 ms earlier at 0.005, halfway between at 0.0025
    fake = SimpleNamespace(qids=torch.arange(7, 38), vids=torch.arange(6, 37),
                           qpos=torch.full((1, 38), 4.0), qvel=torch.full((1, 37), 4.0),
                           _snap=True, _snap_t=[(torch.full((1, 38), float(k)), torch.full((1, 37), float(k))) for k in (1, 2, 3)])
    for age, want in ((0.0, 4.0), (0.005, 3.0), (0.0025, 3.5), (0.015, 1.0), (0.1, 1.0)):
        assert torch.allclose(WarpSim.state_aged(fake, torch.tensor([age])), torch.full((1, 65), want))


def test_mocap_latency_shows_the_base_pose_of_earlier_ticks_and_nothing_else():
    """With a late mocap stream the frame carries the base pose of ``mocap_lag`` ticks ago (gravity, heading, base
    position, the target relative to the base); gyro, joints and the strike clock stay live. A dropout still wins,
    and an environment without delay reads the live pose."""
    from types import SimpleNamespace

    from supermimic_hope.core.task import FourStrokeTask, TaskCfg

    live, old, held = random_state(3, seed=1), random_state(3, seed=2), random_state(3, seed=3)
    task = SimpleNamespace(cfg=TaskCfg(), active=torch.ones(31), _mocap_noise=torch.zeros(3), _mocap_rpy_noise=torch.zeros(3))
    tape = dict(mocap_bias=torch.zeros(3, 3), mocap_rpy=torch.zeros(3, 3), obs_tpos=torch.tensor([[0.5, -0.3, 1.0]] * 3),
                obs_tvel=torch.ones(3, 3), tts=torch.tensor([0.3, 0.3, 0.3]), idle=torch.zeros(3), q0=torch.zeros(3, 31),
                mocap_hold=torch.tensor([0.0, 0.0, 1.0]), mocap_pose=held[:, :7],
                mocap_late=old[:, :7], mocap_lag=torch.tensor([3.0, 0.0, 2.0]))
    a_prev = torch.zeros(3, 31)
    plain = {k: v for k, v in tape.items() if k not in ("mocap_late", "mocap_lag")}
    out = FourStrokeTask.frame(task, live, a_prev, tape, noise=False)
    from_live = FourStrokeTask.frame(task, live, a_prev, dict(plain, mocap_hold=torch.zeros(3)), noise=False)
    swapped = live.clone()
    swapped[:, :7] = old[:, :7]
    from_old = FourStrokeTask.frame(task, swapped, a_prev, dict(plain, mocap_hold=torch.zeros(3)), noise=False)
    swapped[:, :7] = held[:, :7]
    from_held = FourStrokeTask.frame(task, swapped, a_prev, dict(plain, mocap_hold=torch.zeros(3)), noise=False)
    assert torch.equal(out[0], from_old[0])  # late: exactly the frame of the old pose with the live rest
    assert torch.equal(out[0, :96], from_live[0, :96]) and torch.equal(out[0, 106:], from_live[0, 106:])
    assert not torch.allclose(out[0, 96:106], from_live[0, 96:106])
    assert torch.equal(out[1], from_live[1])  # no delay: the live pose
    assert torch.equal(out[2], from_held[2])  # a dropout holds its own pose, late stream or not
    # the tape's entry: the pose ``lag`` slots before the newest of the ring, and nothing at all when the delay is off
    ring = torch.arange(3 * 4 * 7, dtype=torch.float32).view(3, 4, 7)
    fake = SimpleNamespace(cfg=TaskCfg(mocap_delay_ticks=(0, 3)), N=3, mocap_ring=ring, mocap_lag=torch.tensor([0, 1, 3]))
    entry = FourStrokeTask._mocap_late(fake)
    assert torch.equal(entry["mocap_late"], torch.stack((ring[0, 3], ring[1, 2], ring[2, 0])))
    assert torch.equal(entry["mocap_lag"], torch.tensor([0.0, 1.0, 3.0]))
    assert FourStrokeTask._mocap_late(SimpleNamespace(cfg=TaskCfg())) == {}
    # mocap_delay_hold_only: the late pose on hold ticks, the live one during a stroke
    task.cfg = TaskCfg(mocap_delay_hold_only=True)
    both = dict(plain, mocap_hold=torch.zeros(3), mocap_late=old[:, :7], mocap_lag=torch.tensor([3.0, 3.0, 0.0]),
                in_hold=torch.tensor([1.0, 0.0, 1.0]))
    out = FourStrokeTask.frame(task, live, a_prev, both, noise=False)
    assert torch.equal(out[0], from_old[0]) and torch.equal(out[1], from_live[1]) and torch.equal(out[2], from_live[2])


def test_direct_step_reference_is_the_step_clip_under_a_direct_arm():
    """A step row of the extra bank: root, legs and left arm follow the family's clip with its last
    ``extra_step_lead_s`` compressed into the notice, waist and right arm go HOLD -> strike pose; a stand row
    beside it keeps root and legs at HOLD."""
    from types import SimpleNamespace

    from supermimic_hope.core.task import LAST_FRAME, RIGHT_ARM, STRIKE_FRAME, FourStrokeTask, TaskCfg

    torch.manual_seed(0)
    cfg = TaskCfg()
    hold = torch.zeros(75)
    hold[2], hold[3], hold[13:44] = 1.0, 1.0, torch.randn(31) * 0.1
    clip = hold.repeat(4, LAST_FRAME + 1, 1)
    ramp = torch.linspace(0, 1, LAST_FRAME + 1)[None, :, None]
    clip = clip + ramp * torch.randn(4, 1, 75) * 0.2  # every clip drifts away from HOLD, frame by frame
    stroke = torch.tensor((2, 5, 8) + RIGHT_ARM)
    cols = torch.zeros(75, dtype=torch.bool)
    cols[13 + stroke] = cols[44 + stroke] = True
    offset, speed = torch.zeros(2, 31), torch.zeros(2, 31)  # a bank row: waist and right arm only
    offset[:, stroke], speed[:, stroke] = torch.randn(2, 10) * 0.3, torch.randn(2, 10) * 3.0
    notice = torch.tensor([0.40, 0.40])
    task = SimpleNamespace(cfg=cfg, dt=0.02, clip=clip, hold_ref=hold, T=torch.tensor(cfg.minimum_lead), L=torch.tensor(cfg.complete_lead),
                           family=torch.tensor([2, 0]), row=torch.tensor([7, 8]), extra=torch.tensor([7, 8]), extra_steps=True,
                           extra_q=offset, extra_dq=speed, direct=torch.tensor([True, True]), notice=notice, hold=torch.zeros(2, dtype=torch.long),
                           arm=torch.tensor(RIGHT_ARM), q_dq=torch.zeros(9, 7), q_ddq=torch.zeros(9, 7), _stroke_cols=cols,
                           extra_front=torch.zeros(2, 31),
                           soft_lo=torch.full((31,), -9.0), soft_hi=torch.full((31,), 9.0))
    task._direct = lambda row, r: FourStrokeTask._direct(task, row, r)

    def at(r):
        task.k = torch.full((2,), STRIKE_FRAME - round(r / 0.02), dtype=torch.long)
        return FourStrokeTask._reference(task)[0]

    start, strike = at(0.40), at(0.0)
    first = STRIKE_FRAME - round(cfg.extra_step_lead_s / 0.02)
    assert torch.allclose(start[0, ~cols], clip[2, first, ~cols])  # the clip, extra_step_lead_s before its strike
    assert torch.allclose(start[0, 13 + stroke], hold[13 + stroke], atol=1e-6)  # the arm starts at HOLD
    assert torch.allclose(strike[0, ~cols], clip[2, STRIKE_FRAME, ~cols])  # the clip's own strike frame
    assert torch.allclose(strike[0, 13 + stroke], hold[13 + stroke] + offset[0, stroke], atol=1e-6)
    assert torch.allclose(strike[0, 44 + stroke], speed[0, stroke], atol=1e-5)
    middle = at(0.20)
    frame = STRIKE_FRAME - round((0.20 + (cfg.extra_step_lead_s - 0.40) * 0.5) / 0.02)  # the warp's midpoint
    assert torch.allclose(middle[0, :7], clip[2, frame, :7])
    after = at(-0.30)
    assert torch.allclose(after[0, ~cols], clip[2, STRIKE_FRAME + 15, ~cols])  # the clip's own pace after the strike
    for ref in (start, strike, middle, after):  # the stand row: root and legs never leave HOLD
        assert torch.allclose(ref[1, ~cols], hold[~cols], atol=1e-6)


def test_a_step_announced_early_is_taken_early_and_waits_planted():
    """``extra_step_early``: with more notice than its first number the step clip runs ahead of the stroke by the
    difference (at most the second number): it starts at the announcement as before, reaches its strike frame that
    much before the strike and stands there with zero rates; the arm's clock is untouched. A step announced at the
    first number or later, and a stand stroke, are as without the option."""
    from types import SimpleNamespace

    from supermimic_hope.core.task import LAST_FRAME, RIGHT_ARM, STRIKE_FRAME, FourStrokeTask, TaskCfg

    torch.manual_seed(0)
    hold = torch.zeros(75)
    hold[2], hold[3], hold[13:44] = 1.0, 1.0, torch.randn(31) * 0.1
    clip = hold.repeat(4, LAST_FRAME + 1, 1)
    ramp = torch.linspace(0, 1, LAST_FRAME + 1)[None, :, None]
    clip = clip + ramp * torch.randn(4, 1, 75) * 0.2
    clip[:, :, 7:13] = 0.3
    stroke = torch.tensor((2, 5, 8) + RIGHT_ARM)
    cols = torch.zeros(75, dtype=torch.bool)
    cols[13 + stroke] = cols[44 + stroke] = True
    offset, speed = torch.zeros(3, 31), torch.zeros(3, 31)
    offset[:, stroke], speed[:, stroke] = torch.randn(3, 10) * 0.3, torch.randn(3, 10) * 3.0

    def build(early):
        cfg = TaskCfg(extra_step_early=early)
        task = SimpleNamespace(cfg=cfg, dt=0.02, clip=clip, hold_ref=hold, T=torch.tensor(cfg.minimum_lead), L=torch.tensor(cfg.complete_lead),
                               family=torch.tensor([2, 2, 0]), row=torch.tensor([6, 7, 8]), extra=torch.tensor([6, 7, 8]), extra_steps=True,
                               extra_q=offset, extra_dq=speed, direct=torch.tensor([True, True, True]), notice=torch.tensor([0.50, 0.34, 0.50]),
                               hold=torch.zeros(3, dtype=torch.long), arm=torch.tensor(RIGHT_ARM), q_dq=torch.zeros(9, 7), q_ddq=torch.zeros(9, 7),
                               _stroke_cols=cols, extra_front=torch.zeros(3, 31), soft_lo=torch.full((31,), -9.0), soft_hi=torch.full((31,), 9.0))
        task._direct = lambda row, r: FourStrokeTask._direct(task, row, r)

        def at(r):
            task.k = torch.full((3,), STRIKE_FRAME - round(r / 0.02), dtype=torch.long)
            return FourStrokeTask._reference(task)[0]
        return cfg, at

    cfg, at = build((0.36, 0.10))
    _, plain = build((0.0, 0.0))
    first = STRIKE_FRAME - round(cfg.extra_step_lead_s / 0.02)
    assert torch.allclose(at(0.50)[0, ~cols], plain(0.50)[0, ~cols])  # the announcement: the clip's start either way
    assert torch.allclose(at(0.50)[0, :7], clip[2, first, :7])
    for r in (0.10, 0.06, 0.02):  # the step is done 0.10 s before the strike and stands in the clip's strike frame
        ref = at(r)
        assert torch.allclose(ref[0, :7], clip[2, STRIKE_FRAME, :7])
        assert torch.allclose(ref[0, 13:44][~cols[13:44]], clip[2, STRIKE_FRAME, 13:44][~cols[13:44]])
        assert float(ref[0, 7:13].abs().max()) == 0.0 and float(ref[0, 44:][~cols[44:]].abs().max()) == 0.0
    # in between it is where a step with 0.40 s of notice would be 0.10 s later
    task_frame = STRIKE_FRAME - round((0.20 + (cfg.extra_step_lead_s - 0.40) * 0.5) / 0.02)
    assert torch.allclose(at(0.30)[0, :7], clip[2, task_frame, :7])
    assert not torch.allclose(at(0.30)[0, :7], plain(0.30)[0, :7])
    for r in (0.50, 0.30, 0.10, 0.0, -0.30):  # the arm, the late step and the stand stroke: unchanged
        a, b = at(r), plain(r)
        assert torch.allclose(a[0, cols], b[0, cols])
        if r <= 0.34:
            assert torch.allclose(a[1], b[1])
        assert torch.allclose(a[2], b[2])
    assert torch.allclose(at(0.0)[0, ~cols], clip[2, STRIKE_FRAME, ~cols]) and torch.allclose(at(-0.30)[0], plain(-0.30)[0])


def test_the_step_to_the_right_can_start_from_a_later_frame_of_its_clip():
    """``jam_step_lead_s``: a ``step_cross`` row's legs start that long before the clip's strike frame (the recorded
    clip stands still before); the other step rows keep ``extra_step_lead_s``."""
    from types import SimpleNamespace

    from supermimic_hope.core.task import LAST_FRAME, RIGHT_ARM, STRIKE_FRAME, FourStrokeTask, TaskCfg

    torch.manual_seed(0)
    cfg = TaskCfg(jam_step_lead_s=0.30)
    hold = torch.zeros(75)
    hold[2], hold[3], hold[13:44] = 1.0, 1.0, torch.randn(31) * 0.1
    clip = hold.repeat(5, LAST_FRAME + 1, 1)
    clip = clip + torch.linspace(0, 1, LAST_FRAME + 1)[None, :, None] * torch.randn(5, 1, 75) * 0.2
    stroke = torch.tensor((2, 5, 8) + RIGHT_ARM)
    cols = torch.zeros(75, dtype=torch.bool)
    cols[13 + stroke] = cols[44 + stroke] = True
    offset, speed = torch.zeros(2, 31), torch.zeros(2, 31)
    task = SimpleNamespace(cfg=cfg, dt=0.02, clip=clip, hold_ref=hold, T=torch.tensor(cfg.minimum_lead + (0.4,))[:5], L=torch.tensor(cfg.complete_lead + (1.0,))[:5],
                           family=torch.tensor([3, 3]), row=torch.tensor([7, 8]), extra=torch.tensor([7, 8]), extra_steps=True,
                           extra_q=offset, extra_dq=speed, direct=torch.tensor([True, True]), notice=torch.tensor([0.40, 0.40]),
                           hold=torch.zeros(2, dtype=torch.long), arm=torch.tensor(RIGHT_ARM), q_dq=torch.zeros(9, 7), q_ddq=torch.zeros(9, 7),
                           _stroke_cols=cols, extra_front=torch.zeros(2, 31), soft_lo=torch.full((31,), -9.0), soft_hi=torch.full((31,), 9.0),
                           cross=torch.tensor([True, False]), _jam_legs=4)
    task._direct = lambda row, r: FourStrokeTask._direct(task, row, r)

    def at(r):
        task.k = torch.full((2,), STRIKE_FRAME - round(r / 0.02), dtype=torch.long)
        return FourStrokeTask._reference(task)[0]

    start, strike = at(0.40), at(0.0)
    assert torch.allclose(start[0, :7], clip[4, STRIKE_FRAME - 20, :7])  # the clip itself from 0.40 s (longer than 0.30 s: no fitting)
    assert torch.allclose(start[1, :7], clip[3, STRIKE_FRAME - round(cfg.extra_step_lead_s / 0.02), :7])
    assert torch.allclose(strike[0, :7], clip[4, STRIKE_FRAME, :7]) and torch.allclose(strike[1, :7], clip[3, STRIKE_FRAME, :7])
    task.notice = torch.tensor([0.20, 0.20])
    assert torch.allclose(at(0.20)[0, :7], clip[4, STRIKE_FRAME - 15, :7])  # less notice than 0.30 s: the last 0.30 s fitted into it


def test_a_strike_that_moves_keeps_the_reference_continuous_and_on_time():
    """``retime_probability``: when the strike time moves during a stroke the clock jumps and the reference does not:
    on that tick it is where it was, it then runs faster (strike earlier) or slower (later), never beyond
    ``retime_rate``, with a velocity that is the derivative of its position along the new clock, and from
    ``retime_settle_s`` before the strike it is the unmoved reference: strike pose and velocity at the new time."""
    from types import SimpleNamespace

    from supermimic_hope.core.task import LAST_FRAME, RIGHT_ARM, STRIKE_FRAME, FourStrokeTask, TaskCfg

    torch.manual_seed(0)
    cfg = TaskCfg(retime_probability=1.0)
    dt = 0.004  # a fine clock, for the derivative
    hold = torch.zeros(75)
    hold[2], hold[3], hold[13:44] = 1.0, 1.0, torch.randn(31) * 0.1
    clip = hold.repeat(4, LAST_FRAME + 1, 1)
    stroke = torch.tensor((2, 5, 8) + RIGHT_ARM)
    cols = torch.zeros(75, dtype=torch.bool)
    cols[13 + stroke] = cols[44 + stroke] = True
    offset, speed = torch.zeros(2, 31), torch.zeros(2, 31)
    offset[:, stroke], speed[:, stroke] = torch.randn(2, 10) * 0.3, torch.randn(2, 10) * 3.0
    n = 3  # strike 20 ms earlier, unmoved, 20 ms later; all told 0.12 s before the new strike
    task = SimpleNamespace(cfg=cfg, dt=dt, clip=clip, hold_ref=hold, T=torch.tensor(cfg.minimum_lead), L=torch.tensor(cfg.complete_lead),
                           family=torch.zeros(n, dtype=torch.long), row=torch.tensor([7, 8, 8]), extra=torch.tensor([7, 8]), extra_steps=True,
                           extra_q=offset, extra_dq=speed, direct=torch.ones(n, dtype=torch.bool), notice=torch.full((n,), 0.22),
                           hold=torch.zeros(n, dtype=torch.long), arm=torch.tensor(RIGHT_ARM), q_dq=torch.zeros(9, 7), q_ddq=torch.zeros(9, 7),
                           _stroke_cols=cols, extra_front=torch.zeros(2, 31), soft_lo=torch.full((31,), -9.0), soft_hi=torch.full((31,), 9.0))
    task._direct = lambda row, r: FourStrokeTask._direct(task, row, r)
    shift = torch.tensor([-0.02, 0.0, 0.02])

    def at(r, moved=True):  # the reference r seconds before the strike, after (or without) the move
        task.k = torch.full((n,), STRIKE_FRAME - round(r / dt), dtype=torch.long)
        task.rt_amp, task.rt_from = (shift.clone(), torch.full((n,), 0.12)) if moved else (torch.zeros(n), torch.zeros(n))
        ref, tts = FourStrokeTask._reference(task)[:2]
        assert torch.allclose(tts, torch.full((n,), float(r)), atol=1e-6)  # the clock is the new one
        return ref

    q, qd = slice(13, 44), slice(44, 75)
    on_the_tick = at(0.12)
    for j in range(n):  # where the old clock had it: 0.12 - shift before the old strike
        old = at(0.12 - float(shift[j]), moved=False)
        assert torch.allclose(on_the_tick[j], old[j], atol=1e-5)
    plain = {r: at(r, moved=False) for r in (0.02, 0.012, 0.0, -0.1)}
    for r, x in plain.items():  # settled: the unmoved reference from 0.02 s before the strike on
        assert torch.allclose(at(r), x, atol=1e-5)
    assert torch.allclose(at(0.0)[:, q], hold[q] + offset[[0, 1, 1]], atol=1e-5)
    assert torch.allclose(at(0.0)[:, qd], speed[[0, 1, 1]], atol=1e-4)
    span = 0.12 - cfg.retime_settle_s
    for r in (0.10, 0.08, 0.06, 0.04):
        x, y = at(r), at(r, moved=False)
        numeric = (at(r - dt)[:, q] - at(r + dt)[:, q]) / (2 * dt)  # r counts down
        assert torch.allclose(x[:, qd], numeric, atol=0.05)
        assert torch.allclose(x[1], y[1], atol=1e-6)  # the stroke whose strike stayed
        w = (r - cfg.retime_settle_s) / span
        phase = r - shift * w * w * (3 - 2 * w)  # behind the clock for the earlier strike, ahead of it for the later one
        pace = 1 - shift * 6 * w * (1 - w) / span
        path = FourStrokeTask._direct(task, task.row, phase)
        assert torch.allclose(x[:, q], path[:, q], atol=1e-5)
        assert torch.allclose(x[:, qd], path[:, qd] * pace[:, None], atol=1e-4)
        assert pace[0] > 1 > pace[2] > 0.5 and pace[0] <= cfg.retime_rate
    # the fastest the phase runs here: 1 + 1.5 * 0.02 / 0.10 = 1.3, half way
    assert abs(1 + 0.02 * 6 * 0.25 / span - 1.3) < 1e-6


def test_trace_error_is_the_command_in_force_and_freezes_at_the_floor():
    """``target_trace``: the actor is told the error of the real Planner's command in force at the current time to the
    strike; from ``target_trace_floor_s`` before the strike on (the Runner's freeze) it is the error of that instant, also
    after the strike; a stroke's gain mirrors y or switches the trace off."""
    from supermimic_hope.core.task import trace_error

    grid = torch.arange(0.50, 0.03, -0.02)  # 0.50 ... 0.04
    trace = torch.stack((grid, 2 * grid, 3 * grid), -1)[None].repeat(3, 1, 1) * torch.tensor([1.0, 10.0, 100.0])[:, None, None]
    row = torch.tensor([0, 1, 2, 1])
    gain = torch.tensor([[1.0, 1.0, 1.0], [1.0, -1.0, 1.0], [0.0, 0.0, 0.0], [1.0, 1.0, 1.0]])

    def at(tts, floor=0.0):
        return trace_error(trace, row, gain, torch.full((4,), tts), floor, 0.50, 0.02)

    e = at(0.40)
    assert torch.allclose(e[0], torch.tensor([0.40, 0.80, 1.20]), atol=1e-5)
    assert torch.allclose(e[1], torch.tensor([4.0, -8.0, 12.0]), atol=1e-4)  # y mirrored
    assert torch.allclose(e[2], torch.zeros(3))  # an exact command
    assert torch.allclose(e[3], torch.tensor([4.0, 8.0, 12.0]), atol=1e-4)
    assert torch.allclose(at(0.70)[0], torch.tensor([0.50, 1.00, 1.50]), atol=1e-5)  # before the grid: its first entry (the commit)
    assert torch.allclose(at(0.10, floor=0.20)[0], torch.tensor([0.20, 0.40, 0.60]), atol=1e-5)  # frozen at the floor
    assert torch.allclose(at(-0.30, floor=0.20)[0], torch.tensor([0.20, 0.40, 0.60]), atol=1e-5)  # ... and after the strike
    assert torch.allclose(at(0.01)[0], torch.tensor([0.04, 0.08, 0.12]), atol=1e-5)  # no floor: the last revision
    assert torch.allclose(at(0.30, floor=0.60)[0], torch.tensor([0.50, 1.00, 1.50]), atol=1e-5)  # a floor before the grid: the commit only


def test_body_weights_leave_the_upper_body_out_of_the_tracking_means():
    """A stroke asked without a pose (TaskCfg.extra_free): bodies with weight 0 do not count in the body and
    trunk kernels, so an arm far from the reference costs nothing while the legs still do."""
    from supermimic_hope.core.tracking import tracking_terms

    torch.manual_seed(0)
    B, n = 3, 6
    eye = torch.eye(3).expand(B, n, 3, 3).clone()
    ref_bodies = (torch.randn(B, n, 3), eye.clone(), torch.zeros(B, n, 3), torch.zeros(B, n, 3))
    s = torch.zeros(B, 75)
    s[:, 3] = 1.0
    s[:, 0:3] = ref_bodies[0][:, 0]
    ref = s.clone()
    track, trunk = torch.arange(n), torch.tensor([0, 3])
    moved = tuple(x.clone() for x in ref_bodies)
    moved[0][:, 3:] += 0.5  # the upper bodies (3, 4, 5) half a metre away, the torso turned
    moved[1][:, 3] = torch.tensor([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
    weight = torch.tensor([1.0, 1.0, 1.0, 0.0, 0.0, 0.0]).expand(B, n)
    plain = tracking_terms(s, moved, ref, ref_bodies, track, trunk=trunk)
    free = tracking_terms(s, moved, ref, ref_bodies, track, trunk=trunk, weight=weight)
    for key in ("body_pos", "body_ori", "trunk_ori"):
        assert torch.allclose(free[key], torch.ones(B), atol=1e-6) and (plain[key] < 0.9).all()
    legs = tuple(x.clone() for x in ref_bodies)
    legs[0][:, 1] += 0.5  # a leg away: counts either way
    assert (tracking_terms(s, legs, ref, ref_bodies, track, trunk=trunk, weight=weight)["body_pos"] < 0.9).all()


def test_torque_demand_is_the_pd_torque_over_the_motor_limit():
    """TaskCfg.torque_limit: what a command asks of each motor, kp (q_des - q) - kd qd over the limit, with the
    passive joints left out; a command 0.3 rad ahead of a wrist at rest is at its 6 N m limit."""
    from types import SimpleNamespace

    from supermimic_hope.core.task import NJ, FourStrokeTask

    ns = SimpleNamespace(policy_kp=torch.full((NJ,), 20.0), policy_kd=torch.full((NJ,), 2.0),
                         effort=torch.full((NJ,), 6.0), active=torch.ones(NJ))
    ns.active[3] = 0.0
    s = torch.zeros(2, 13 + 2 * NJ)
    q_exec = torch.zeros(2, NJ)
    q_exec[0, 5], q_exec[0, 3] = 0.3, 1.0  # at the limit; a passive joint
    s[1, 13 + NJ + 7] = 4.5  # moving at 4.5 rad/s under a command at rest: kd qd = 9 N m
    ratio = FourStrokeTask.torque_demand(ns, s, q_exec)
    assert torch.isclose(ratio[0, 5], torch.tensor(1.0)) and ratio[0, 3] == 0 and torch.isclose(ratio[1, 7], torch.tensor(1.5))
    assert ratio.sum() == ratio[0, 5] + ratio[1, 7]


def test_trunk_still_counts_the_waist_rates_in_the_hold_only():
    """``trunk_still``: zero with the waist at rest, a penalty for a waist joint that moves, only while the reference is in its
    hold (and old enough); the waist's pose and the other joints do not count."""
    from types import SimpleNamespace

    from supermimic_hope.core.task import NJ, RIGHT_ARM, FourStrokeTask, TaskCfg

    waist = torch.tensor([2, 5, 8])  # waist yaw, roll, pitch
    task = SimpleNamespace(cfg=TaskCfg(trunk_still=2.0, trunk_still_after_s=0.5), stroke_joints=torch.cat((waist, torch.tensor(RIGHT_ARM))))
    ref = torch.zeros(6, 13 + 2 * NJ)
    qd = torch.zeros(6, NJ)
    qd[1, 5] = 0.04  # the waist roll at the robot's sway
    qd[2, 5] = 0.02  # ... at ft128's
    qd[3, RIGHT_ARM[3]], qd[3, 0] = 1.0, 1.0  # an elbow and a hip: not this term's
    qd[4, 5] = 0.04  # the same sway during a stroke
    qd[5, 5] = 0.04  # ... in a hold that has just begun
    in_hold = torch.tensor([1.0, 1.0, 1.0, 1.0, 0.0, 1.0])
    age = torch.tensor([2.0, 2.0, 2.0, 2.0, 0.0, 0.2])
    r = FourStrokeTask._trunk_still(task, qd, ref, in_hold, age)
    assert r[0] == 0 and r[3] == 0 and r[4] == 0 and r[5] == 0
    assert -2.0 < r[1] < r[2] < 0 and r[1] < -0.5 and r[2] > -0.3
    moving_ref = ref.clone()
    moving_ref[1, 13 + NJ + 5] = 0.04  # a reference that moves: following it is not a penalty
    assert FourStrokeTask._trunk_still(task, qd, moving_ref, in_hold, age)[1] == 0


def test_hold_upright_prices_a_small_lean_in_the_settled_hold_only():
    """``hold_upright``: full reward on the reference's attitude, most of it gone at a 2 deg pitch (the lean of ft200 205000
    under a steady load), a turned heading costs nothing, and nothing is paid during a stroke or in a hold that has just begun."""
    import math
    from types import SimpleNamespace

    from supermimic_hope.core.task import NJ, FourStrokeTask, TaskCfg

    def state(pitch=0.0, roll=0.0, yaw=0.0):
        s = torch.zeros(13 + 2 * NJ)
        cy, sy, cp, sp, cr, sr = (f(a / 2) for a in (yaw, pitch, roll) for f in (math.cos, math.sin))
        s[3:7] = torch.tensor([cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy])
        return s

    deg = math.pi / 180
    task = SimpleNamespace(cfg=TaskCfg(hold_upright=1.0, hold_upright_std=0.02, hold_upright_after_s=0.5))
    s = torch.stack((state(), state(pitch=-2 * deg), state(pitch=-0.5 * deg), state(roll=2 * deg), state(yaw=20 * deg),
                     state(pitch=-2 * deg), state(pitch=-2 * deg), state(pitch=-3 * deg)))
    ref = torch.stack([state()] * 7 + [state(pitch=-3 * deg)])
    in_hold = torch.tensor([1.0, 1.0, 1.0, 1.0, 1.0, 0.0, 1.0, 1.0])
    age = torch.tensor([2.0, 2.0, 2.0, 2.0, 2.0, 0.0, 0.2, 2.0])
    r = FourStrokeTask._hold_upright(task, s, ref, in_hold, age)
    assert torch.isclose(r[0], torch.tensor(1.0)) and torch.isclose(r[4], torch.tensor(1.0), atol=1e-4) and torch.isclose(r[7], torch.tensor(1.0), atol=1e-4)
    assert r[1] < 0.06 and torch.isclose(r[1], r[3], atol=1e-3) and 0.75 < r[2] < 0.9
    assert r[5] == 0 and r[6] == 0


def test_step_reach_can_leave_the_hold_alone():
    """``step_reach``: zero with the feet on the reference's place, a penalty for feet away from it; with
    ``step_reach_in_hold`` off the same feet cost nothing while the reference is in its hold."""
    from types import SimpleNamespace

    from supermimic_hope.core.task import FourStrokeTask, TaskCfg

    ref = torch.zeros(4, 2, 2)
    feet = ref.clone()
    feet[1, :, 1] = 0.04  # both feet 4 cm to the side, in the hold
    feet[2, 0, 1] = 0.20  # one foot 20 cm short of its step, in a stroke
    feet[3, :, 1] = 0.04  # 4 cm to the side, in a stroke
    in_hold = torch.tensor([1.0, 1.0, 0.0, 0.0])
    always = FourStrokeTask._step_reach(SimpleNamespace(cfg=TaskCfg(step_reach=2.0)), feet, ref, in_hold)
    assert always[0] == 0 and torch.isclose(always[1], always[3]) and -0.2 < always[1] < -0.1 and always[2] < -1.0
    gated = FourStrokeTask._step_reach(SimpleNamespace(cfg=TaskCfg(step_reach=2.0, step_reach_in_hold=False)), feet, ref, in_hold)
    assert gated[0] == 0 and gated[1] == 0 and torch.equal(gated[2:], always[2:])


def test_slow_action_sees_a_slow_swing_in_the_hold_after_a_stroke_only():
    """``hold_action_slow``: what is left of the action after its running mean is taken out twice. In an old hold after a
    stroke a command swinging at 0.5 Hz keeps most of its square, a constant command and a steadily creeping one nothing;
    outside the hold, in a young hold and before the first ball the means are the action itself."""
    import math
    from types import SimpleNamespace

    from supermimic_hope.core.task import NJ, FourStrokeTask, TaskCfg

    task = SimpleNamespace(cfg=TaskCfg(hold_action_slow=-1.0), dt=0.02)
    task._slow_hold = lambda tape: FourStrokeTask._slow_hold(task, tape)
    # swing in an old hold | constant | creep | swing in a stroke | swing in a young hold | swing before the first ball
    in_hold = torch.tensor([1.0, 1.0, 1.0, 0.0, 1.0, 1.0])
    age = torch.tensor([5.0, 5.0, 5.0, 0.0, 0.2, 5.0])
    idle = torch.tensor([0.0, 0.0, 0.0, 0.0, 0.0, 1.0])
    tape = dict(in_hold=in_hold, hold_age=age, idle=idle)
    slow, left = None, []
    for k in range(500):
        swing, creep = 0.05 * math.sin(2 * math.pi * 0.5 * k * 0.02), 0.002 * k
        a = torch.tensor([swing, 0.3, creep, swing, swing, swing])[:, None].repeat(1, NJ)
        if slow is None:
            slow = torch.cat((a, a), -1)
        left.append(FourStrokeTask.slow_part(slow, a).square().mean(-1))
        slow = FourStrokeTask.slow_action(task, slow, a, tape)
    left = torch.stack(left)[250:].mean(0)
    assert left[0] > 0.6 * 0.05 ** 2 / 2  # most of the swing
    assert left[1] == 0 and left[2] < 0.01 * left[0]  # rest and a steady creep cost nothing
    assert (left[3:] < 0.01 * left[0]).all()  # there only the change from the tick before is left (and the term's weight is 0)
    # with quiet worlds the term counts by 1 - the world's share of the sensor noise
    assert FourStrokeTask._slow_weight(task, tape).tolist() == [1.0, 1.0, 1.0, 0.0, 0.0, 0.0]
    share = FourStrokeTask._slow_weight(task, dict(tape, noise_scale=torch.tensor([0.0, 1.0, 0.25, 0.0, 0.0, 0.0])))
    assert share.tolist() == [1.0, 0.0, 0.75, 0.0, 0.0, 0.0]


def test_arm_rest_counts_both_arms_in_the_hold_only():
    """``arm_rest``: zero with both arms on the reference and at rest, a penalty for an arm joint off HOLD or moving, only while
    the reference is in its hold; the waist and the legs do not count."""
    from types import SimpleNamespace

    from supermimic_hope.core.task import LEFT_ARM, NJ, RIGHT_ARM, FourStrokeTask, TaskCfg

    task = SimpleNamespace(cfg=TaskCfg(arm_rest=2.0), both_arms=torch.tensor(LEFT_ARM + RIGHT_ARM))
    ref = torch.zeros(6, 13 + 2 * NJ)
    ref[:, 13:13 + NJ] = torch.linspace(-0.5, 0.5, NJ)
    q, qd = ref[:, 13:13 + NJ].clone(), torch.zeros(6, NJ)
    q[1, RIGHT_ARM[0]] += 0.15  # the right shoulder pitch off HOLD
    q[2, LEFT_ARM[5]] += 0.15  # the left wrist pitch
    qd[3, RIGHT_ARM[3]] = 1.0  # the elbow moving
    q[4, 2], q[4, 0] = q[4, 2] + 0.5, q[4, 0] + 0.5  # waist yaw and a hip: not this term's
    q[5, RIGHT_ARM[0]] += 0.15  # the same offset during a stroke
    in_hold = torch.tensor([1.0, 1.0, 1.0, 1.0, 1.0, 0.0])
    r = FourStrokeTask._arm_rest(task, q, qd, ref, in_hold)
    assert r[0] == 0 and r[4] == 0 and r[5] == 0
    assert torch.isclose(r[1], r[2]) and -1.0 < r[1] < -0.2 and -1.0 < r[3] < -0.5
    both = q.clone()
    both[1, LEFT_ARM[5]] += 0.15
    assert FourStrokeTask._arm_rest(task, both, qd, ref, in_hold)[1] < r[1]
    # far from HOLD the narrow kernel is flat; the wide one still tells 0.3 rad from 0.4 rad
    far = ref[:2, 13:13 + NJ].clone()
    far[0, LEFT_ARM + RIGHT_ARM] += 0.3
    far[1, LEFT_ARM + RIGHT_ARM] += 0.4
    narrow = FourStrokeTask._arm_rest(task, far, qd[:2], ref[:2], in_hold[:2])
    assert (narrow[0] - narrow[1]).abs() < 1e-6
    task.cfg.arm_rest_wide_std = 0.25
    wide = FourStrokeTask._arm_rest(task, far, qd[:2], ref[:2], in_hold[:2])
    assert wide[0] - wide[1] > 0.05
    assert FourStrokeTask._arm_rest(task, q, qd, ref, in_hold)[0] == 0
    # ``arm_rest_after_s``: the first part of a hold does not count
    age = torch.tensor([2.0, 0.1, 0.6, 2.0, 2.0, 2.0])
    assert torch.equal(FourStrokeTask._arm_rest(task, q, qd, ref, in_hold, age), FourStrokeTask._arm_rest(task, q, qd, ref, in_hold))
    task.cfg.arm_rest_after_s = 0.5
    late = FourStrokeTask._arm_rest(task, q, qd, ref, in_hold, age)
    assert late[1] == 0 and late[2] < -0.1 and late[3] < -0.5 and late[5] == 0
    # ``arm_rest_return_s``: the end of the stroke counts as well, once the strike is that long past
    task.cfg.arm_rest_after_s = 0.0
    out = torch.zeros(6)
    tts = torch.tensor([-1.2, -1.2, -0.8, 0.3, -1.2, -1.2])
    assert torch.equal(FourStrokeTask._arm_rest(task, q, qd, ref, out, None, tts), torch.zeros(6))
    task.cfg.arm_rest_return_s = 1.0
    ret = FourStrokeTask._arm_rest(task, q, qd, ref, out, None, tts)
    assert ret[1] == FourStrokeTask._arm_rest(task, q, qd, ref, in_hold)[1] < -0.2 and ret[5] == ret[1] and ret[2] == 0 and ret[3] == 0 and ret[0] == 0


def test_the_command_may_jump_after_a_target_move():
    """``target_move_smooth``: for ``target_move_smooth_s`` after a stroke's target moved, starting with the first action that
    can know of it, waist and right arm keep only that share of the smoothness terms; nowhere else, and not in the hold."""
    from types import SimpleNamespace

    from supermimic_hope.core.task import NJ, RIGHT_ARM, FourStrokeTask, TaskCfg

    stroke = torch.tensor((2, 5, 8) + RIGHT_ARM)
    cfg = TaskCfg(target_move_probability=0.5, target_move_smooth=0.1, target_move_smooth_s=0.08)
    task = SimpleNamespace(cfg=cfg, N=6, device="cpu", dt=0.02, extra=None, stroke_joints=stroke,
                           mv_since=torch.tensor([0, 1, 4, 5, 10 ** 6, 2]))
    in_hold = torch.tensor([0, 0, 0, 0, 0, 1])
    w = FourStrokeTask._smooth(task, torch.full((6,), 0.1), in_hold)
    other = torch.ones(NJ, dtype=torch.bool)
    other[stroke] = False
    assert torch.allclose(w[:, other], torch.ones(6, int(other.sum())))
    assert torch.allclose(w[:, stroke], torch.tensor([1.0, 0.1, 0.1, 1.0, 1.0, 1.0])[:, None].expand(6, 10))
    task.cfg = TaskCfg(target_move_probability=0.5)  # the default keeps every weight
    assert torch.allclose(FourStrokeTask._smooth(task, torch.full((6,), 0.1), in_hold), torch.ones(6, NJ))


def test_the_reference_follows_a_target_move():
    """``target_move_follow_s``: the strike pose of a direct stroke is shifted by the least weighted joint travel that carries
    the racket by the move with its face unturned (``_move_shift``), and the reference takes the shift in as a smooth step
    over that time whose rate is in the reference velocity (``_direct``); without a move, or with the option off, the
    reference is the question's."""
    from types import SimpleNamespace

    from supermimic_hope.core.task import NJ, RIGHT_ARM, FourStrokeTask, TaskCfg

    torch.manual_seed(0)
    stroke = torch.tensor((2, 5, 8) + RIGHT_ARM)
    A, Bn = torch.randn(3, 10) * 0.4, torch.randn(3, 10) * 0.5  # a linear arm: racket position and face from the stroke joints
    Bn[2] = 0.0  # the face has two freedoms
    hold = torch.zeros(75)
    hold[2], hold[3] = 1.0, 1.0
    offset = torch.randn(2, NJ) * 0.2
    cfg = TaskCfg(target_move_probability=0.5, target_move_follow_s=0.10)
    cols = torch.zeros(75, dtype=torch.bool)
    task = SimpleNamespace(cfg=cfg, hold_ref=hold, extra=torch.tensor([7, 8]), extra_q=offset, extra_dq=torch.zeros(2, NJ), extra_steps=False,
                           extra_posed=True, stroke_joints=stroke, _stroke_cols=cols, dt=0.02, soft_lo=torch.full((NJ,), -9.0), soft_hi=torch.full((NJ,), 9.0),
                           row=torch.tensor([7, 8, 8]), family=torch.tensor([0, 1, 1]), mv_delta=torch.tensor([[0.0, 0.03, -0.02], [0.0, -0.04, 0.05], [0.0, 0.0, 0.0]]),
                           kin=lambda s: s[:, 13 + stroke],
                           racket=lambda q, sign: (q @ A.T, None, torch.tensor([0.0, 0.0, 1.0]) + q @ Bn.T))
    shift = FourStrokeTask._move_shift(task, torch.arange(3))
    assert shift.shape == (3, NJ)
    other = torch.ones(NJ, dtype=torch.bool)
    other[stroke] = False
    assert shift[:, other].abs().max() == 0  # waist and right arm only
    dq = shift[:, stroke]
    assert torch.allclose(dq @ A.T, task.mv_delta, atol=2e-3)  # the racket goes by the move
    assert (dq @ Bn.T).abs().max() < 2e-2  # and its face stays
    assert shift[2].abs().max() < 1e-6  # no move, no shift
    task.cfg = TaskCfg(target_move_probability=0.5, target_move_follow_s=0.10, target_move_follow_weights=(1.0,) * 10)
    even = FourStrokeTask._move_shift(task, torch.arange(3))[:, stroke]
    assert dq[:2, 1:3].abs().mean() < even[:2, 1:3].abs().mean()  # waist roll and pitch do less of it than unweighted
    # the reference: nothing at the move's tick, all of it 0.10 s later, the rate the derivative of the step
    task.cfg = cfg
    task.extra_front = torch.zeros_like(offset)
    task.notice = torch.full((3,), 0.40)
    task.mv_shift = shift
    r = torch.full((3,), 0.12)
    ref = {}
    for ticks in (0, 2, 5, 10 ** 6):
        task.mv_since = torch.full((3,), ticks)
        ref[ticks] = FourStrokeTask._direct(task, torch.tensor([7, 8, 8]), r.clone())
    task.cfg = TaskCfg(target_move_probability=0.5)
    plain = FourStrokeTask._direct(task, torch.tensor([7, 8, 8]), r.clone())
    blend = (plain[:, 13:44] - hold[13:44])[0, stroke[3]] / offset[0, stroke[3]]  # the share of the strike pose at this phase
    assert torch.allclose(ref[0], plain, atol=1e-6)
    assert torch.allclose(ref[10 ** 6][:, 13:44], plain[:, 13:44] + blend * shift, atol=1e-5)
    assert torch.allclose(ref[5][:, 13:44], ref[10 ** 6][:, 13:44], atol=1e-6)
    assert torch.allclose(ref[2][:, 13:44], plain[:, 13:44] + blend * 0.352 * shift, atol=1e-5)
    assert (ref[2][:2, 44:] - ref[5][:2, 44:]).abs().max() > 0.05  # the step's own rate, gone once it is in


def test_cross_step_reference_takes_the_other_sides_step_clip():
    """A ``step_cross`` row (TaskCfg.jam_bounds): a backhand (family 3) whose root, legs and left arm are the step
    FOREHAND clip's (the step to the right), under its own direct waist and right arm; the plain step backhand beside
    it keeps its own clip."""
    from types import SimpleNamespace

    from supermimic_hope.core.task import LAST_FRAME, RIGHT_ARM, STRIKE_FRAME, FourStrokeTask, TaskCfg

    torch.manual_seed(1)
    cfg = TaskCfg()
    hold = torch.zeros(75)
    hold[2], hold[3], hold[13:44] = 1.0, 1.0, torch.randn(31) * 0.1
    ramp = torch.linspace(0, 1, LAST_FRAME + 1)[None, :, None]
    clip = hold.repeat(4, LAST_FRAME + 1, 1) + ramp * torch.randn(4, 1, 75) * 0.2
    stroke = torch.tensor((2, 5, 8) + RIGHT_ARM)
    cols = torch.zeros(75, dtype=torch.bool)
    cols[13 + stroke] = cols[44 + stroke] = True
    offset, speed = torch.zeros(2, 31), torch.zeros(2, 31)
    offset[:, stroke], speed[:, stroke] = torch.randn(2, 10) * 0.3, torch.randn(2, 10) * 3.0
    task = SimpleNamespace(cfg=cfg, dt=0.02, clip=clip, hold_ref=hold, T=torch.tensor(cfg.minimum_lead), L=torch.tensor(cfg.complete_lead),
                           family=torch.tensor([3, 3]), row=torch.tensor([7, 8]), extra=torch.tensor([7, 8]), extra_steps=True,
                           cross=torch.tensor([True, False]),
                           extra_q=offset, extra_dq=speed, direct=torch.tensor([True, True]), notice=torch.tensor([0.40, 0.40]),
                           hold=torch.zeros(2, dtype=torch.long), arm=torch.tensor(RIGHT_ARM), q_dq=torch.zeros(9, 7), q_ddq=torch.zeros(9, 7),
                           _stroke_cols=cols, extra_front=torch.zeros(2, 31), soft_lo=torch.full((31,), -9.0), soft_hi=torch.full((31,), 9.0))
    task._direct = lambda row, r: FourStrokeTask._direct(task, row, r)
    task.k = torch.full((2,), STRIKE_FRAME, dtype=torch.long)
    strike = FourStrokeTask._reference(task)[0]
    assert torch.allclose(strike[0, ~cols], clip[2, STRIKE_FRAME, ~cols])  # the step forehand's pelvis, legs and left arm
    assert torch.allclose(strike[1, ~cols], clip[3, STRIKE_FRAME, ~cols])  # the step backhand's own
    for i in range(2):  # both strike with their own backhand pose and rates
        assert torch.allclose(strike[i, 13 + stroke], hold[13 + stroke] + offset[i, stroke], atol=1e-6)
        assert torch.allclose(strike[i, 44 + stroke], speed[i, stroke], atol=1e-5)
    # With a recorded clip (TaskCfg.jam_clip: a fifth clip row) the step_cross row takes that clip's pelvis, legs and
    # left arm instead; the plain step backhand still its own.
    task.clip = torch.cat((clip, hold.repeat(1, LAST_FRAME + 1, 1) + ramp * torch.randn(1, 1, 75) * 0.2))
    task._jam_legs = 4
    strike = FourStrokeTask._reference(task)[0]
    assert torch.allclose(strike[0, ~cols], task.clip[4, STRIKE_FRAME, ~cols])
    assert torch.allclose(strike[1, ~cols], task.clip[3, STRIKE_FRAME, ~cols])
    assert torch.allclose(strike[0, 13 + stroke], hold[13 + stroke] + offset[0, stroke], atol=1e-6)
    # TaskCfg.far_clip: more clip rows, the levels of the step backhand clip with the pelvis turned. A row's weight places
    # its root and legs between neighbouring levels (level 0 is the step backhand clip); the step_cross row and a row
    # without weight are untouched; waist and right arm stay the row's own pose.
    levels = hold.repeat(2, LAST_FRAME + 1, 1) + ramp * torch.randn(2, 1, 75) * 0.2
    task.clip = torch.cat((task.clip, levels))
    task.clip[:, :, 3:7] = torch.nn.functional.normalize(task.clip[:, :, 3:7], dim=-1)
    task._far_legs, task._far_levels = 5, 2
    task.far = torch.tensor([1.0, 0.0])
    plain = FourStrokeTask._reference(task)[0]
    assert torch.allclose(plain[0, ~cols], task.clip[4, STRIKE_FRAME, ~cols])  # a step_cross row: the weight is not for it
    assert torch.allclose(plain[1, ~cols], task.clip[3, STRIKE_FRAME, ~cols])
    task.cross = torch.tensor([False, False])
    for w, lo, hi, t in ((1.0, 5, 6, 1.0), (0.5, 3, 5, 1.0), (0.25, 3, 5, 0.5), (0.75, 5, 6, 0.5)):
        task.far = torch.tensor([w, 0.0])
        got = FourStrokeTask._reference(task)[0]
        want = task.clip[lo, STRIKE_FRAME] + t * (task.clip[hi, STRIKE_FRAME] - task.clip[lo, STRIKE_FRAME])
        want[3:7] = want[3:7] / want[3:7].norm()
        assert torch.allclose(got[0, ~cols], want[~cols], atol=1e-6)
        assert torch.allclose(got[0, 3:7].norm(), torch.tensor(1.0), atol=1e-6)
        assert torch.allclose(got[0, 13 + stroke], hold[13 + stroke] + offset[0, stroke], atol=1e-6)
        assert torch.allclose(got[1, ~cols], task.clip[3, STRIKE_FRAME, ~cols])


def test_stored_frames_follow_a_target_move():
    """``target_move_history``: each stored frame's target columns are moved by what the target has moved since the frame was
    taken, nothing else changes, and without a move the frames are untouched; the replay returns the moves at the history rows."""
    from supermimic_hope.core.replay import Tape
    from supermimic_hope.core.task import FourStrokeTask

    torch.manual_seed(0)
    obs = torch.randn(3, 4, 110)
    cum_h = torch.tensor([[[0.0, 0.0, 0.0]] * 3,  # no move
                          [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.03, -0.02]],  # moved before the newest stored frame
                          [[0.0, 0.01, 0.0]] * 3])  # an earlier stroke's move, then this tick's
    cum_now = torch.tensor([[0.0, 0.0, 0.0], [0.0, 0.03, -0.02], [0.0, 0.05, 0.02]])
    out = FourStrokeTask.shifted_history(obs, cum_h, cum_now)
    assert torch.equal(out[0], obs[0])
    assert torch.equal(out[..., :103], obs[..., :103]) and torch.equal(out[..., 106:], obs[..., 106:])
    assert torch.equal(out[:, -1], obs[:, -1])  # the newest frame is what it is
    assert torch.allclose(out[1, :2, 103:106] - obs[1, :2, 103:106], torch.tensor([0.0, 0.03, -0.02]).expand(2, 3))
    assert torch.allclose(out[1, 2, 103:106], obs[1, 2, 103:106])
    assert torch.allclose(out[2, :3, 103:106] - obs[2, :3, 103:106], torch.tensor([0.0, 0.04, 0.02]).expand(3, 3))

    tape = Tape(16, 2, "cpu")
    for t in range(12):
        tape.add({"frame": torch.full((2, 5), float(t)), "tape/mv_cum": torch.full((2, 3), 0.1 * t)}, torch.zeros(2, dtype=torch.bool))
    b = tape.sample(4, 3, history=4, history_extra=("tape/mv_cum",))
    assert b["history"].shape == (4, 4, 5) and b["history/tape/mv_cum"].shape == (4, 4, 3)
    assert torch.allclose(b["history/tape/mv_cum"][..., 0], 0.1 * b["history"][..., 0])
    assert "history/tape/mv_cum" not in tape.sample(4, 3, history=4)


def test_message_damping_of_named_joints_is_replaced():
    """SimCfg.message_kd: "fragment=value" items replace a3.KD for the joints they name and leave the rest."""
    from supermimic_hope import a3

    kd = a3.message_kd(("right_wrist_yaw=1.0",))
    j = a3.JOINTS.index("right_wrist_yaw_joint")
    assert kd[j] == 1.0 and a3.KD[j] == 2.0
    assert all(kd[i] == a3.KD[i] for i in range(len(a3.JOINTS)) if i != j)
    both = a3.message_kd(("wrist_yaw=1.5",))
    assert both[j] == 1.5 and both[a3.JOINTS.index("left_wrist_yaw_joint")] == 1.5
    assert (a3.message_kd(()) == a3.KD).all()
    with pytest.raises(ValueError):
        a3.message_kd(("no_such_joint=1.0",))


def test_a_late_revision_is_not_read_in_the_held_parts():
    """nets.hold_late: under the floor the named parts stay as told when the clock passed it; the rest and every
    revision before the floor are read as they come; an unrevised stroke and the hold are unchanged."""
    import torch
    from supermimic_hope.core.nets import HOLD_PARTS, OBS, Actor, hold_late

    frames = 10
    actor = Actor(frames, (32, 32))
    age, later = actor._follow_age, actor._follow_later
    g = torch.Generator().manual_seed(4)
    h = 0.1 * torch.randn(2, frames, OBS, generator=g)
    pelvis = torch.cumsum(0.002 * torch.randn(2, frames, 3, generator=g), 1) + torch.tensor([0.0, 0.0, 1.05])
    old_cmd, new_cmd = torch.tensor([0.58, -0.20, 1.02, 1.9, 0.1, 0.4]), torch.tensor([0.60, -0.16, 1.10, 1.8, 0.0, 0.6])

    def told(cmd, clock):
        f = h.clone()
        f[:, :, 101:103] = -pelvis[:, :, :2]
        f[:, :, 103:106] = cmd[:3] - pelvis
        f[:, :, 106:109] = cmd[3:]
        f[:, :, 109] = clock
        return f

    cols = dict(place=[103, 104, 105], velocity=[106, 107, 108], clock=[109])
    before, after = told(old_cmd, 0.10 + age), told(new_cmd, 0.04 + age)
    revised = torch.cat((before[:, :-3], after[:, -3:]), 1)  # 60 ms earlier, 8 cm higher, three frames ago: 0.14 s before the old strike
    for parts in (("velocity",), ("place", "velocity"), ("clock",), ("place", "velocity", "clock")):
        got = hold_late(revised, age, later, 0.16, parts)
        assert torch.equal(got[:, :, :103], revised[:, :, :103])
        for part in cols:
            ref = before if part in parts else revised
            assert (got - ref)[:, :, cols[part]].abs().max() < (0.008 if part == "place" else 1e-5), (parts, part)
        assert (hold_late(before, age, later, 0.16, parts) - before).abs().max() < 1e-6  # no revision: unchanged
        early = torch.cat((told(old_cmd, 0.40 + age)[:, :-3], told(new_cmd, 0.34 + age)[:, -3:]), 1)
        assert (hold_late(early, age, later, 0.16, parts) - early).abs().max() < 1e-6  # before the floor the stream is read
        idle = told(old_cmd, torch.full((2, frames), 1.2))
        assert (hold_late(idle, age, later, 0.16, parts) - idle).abs().max() < 1e-6
        # two revisions under the floor: both are held back, the frame at the floor decides
        twice = torch.cat((before[:, :-3], told(new_cmd, 0.07 + age)[:, -3:-1], after[:, -1:]), 1)
        got = hold_late(twice, age, later, 0.16, parts)
        for part in parts:
            assert (got - before)[:, :, cols[part]].abs().max() < (0.012 if part == "place" else 1e-5), (parts, part)

    # "side": a revision across a boundary between two strokes' ranges is told just inside the range held at the floor
    bounds = [-0.68, -0.34, -0.22, 0.44]
    inside, across, within = old_cmd.clone(), new_cmd.clone(), new_cmd.clone()
    inside[1], across[1], within[1] = -0.19, -0.27, -0.10  # stand backhand; the jam band; still the stand backhand
    crossed = torch.cat((told(inside, 0.10 + age)[:, :-3], told(across, 0.10 + age)[:, -3:]), 1)
    got = hold_late(crossed, age, later, 0.24, ("clock", "side"), bounds=bounds)
    y = got[:, :, 104] - got[:, :, 102]
    assert (y[:, -3:] - (-0.22 + 0.002)).abs().max() < 1e-5 and (y[:, :-3] - (-0.19)).abs().max() < 1e-5
    keep = [c for c in range(OBS) if c != 104]
    assert torch.equal(got[:, :, keep], crossed[:, :, keep])  # x, height, velocity and an unrevised clock are read as told
    moved = torch.cat((told(inside, 0.10 + age)[:, :-3], told(within, 0.10 + age)[:, -3:]), 1)
    assert (hold_late(moved, age, later, 0.24, ("clock", "side"), bounds=bounds) - moved).abs().max() < 1e-6
    early = torch.cat((told(inside, 0.40 + age)[:, :-3], told(across, 0.40 + age)[:, -3:]), 1)  # before the floor: the Planner's word
    assert (hold_late(early, age, later, 0.24, ("clock", "side"), bounds=bounds) - early).abs().max() < 1e-6
    far = inside.clone()
    far[1] = 0.60  # the outer ranges have one boundary only
    out = torch.cat((told(far, 0.10 + age)[:, :-3], told(inside, 0.10 + age)[:, -3:]), 1)
    y = hold_late(out, age, later, 0.24, ("side",), bounds=bounds)
    assert ((y[:, -3:, 104] - y[:, -3:, 102]) - (0.44 + 0.002)).abs().max() < 1e-5


def test_a_revised_stroke_reads_as_if_the_newest_command_had_always_been_told():
    """nets.follow_history / Actor.follow: frames of the running stroke take the newest place, velocity and clock; hold
    frames and unrevised strokes stay; old checkpoints load with the flag off; the flag travels with the weights."""
    import torch
    from supermimic_hope.core.nets import OBS, Actor, follow_history

    frames = 10
    actor = Actor(frames, (32, 32))
    age, later = actor._follow_age, actor._follow_later
    g = torch.Generator().manual_seed(3)
    h = 0.1 * torch.randn(2, frames, OBS, generator=g)
    pelvis = torch.cumsum(0.002 * torch.randn(2, frames, 3, generator=g), 1) + torch.tensor([0.0, 0.0, 1.05])
    old_cmd, new_cmd = torch.tensor([0.58, -0.20, 1.02, 1.9, 0.1, 0.4]), torch.tensor([0.60, -0.16, 1.10, 1.8, 0.0, 0.6])

    def told(cmd, clock):
        f = h.clone()
        f[:, :, 101:103] = -pelvis[:, :, :2]
        f[:, :, 103:106] = cmd[:3] - pelvis
        f[:, :, 106:109] = cmd[3:]
        f[:, :, 109] = clock
        return f

    before, after = told(old_cmd, 0.22 + age), told(new_cmd, 0.155 + age)
    revised = torch.cat((before[:, :-3], after[:, -3:]), 1)  # the strike 65 ms earlier and 8 cm higher, three frames ago
    got = follow_history(revised, age, later)
    assert torch.equal(got[:, :, :103], revised[:, :, :103])
    assert (got[:, :, [103, 104, 106, 107, 108, 109]] - after[:, :, [103, 104, 106, 107, 108, 109]]).abs().max() < 1e-5
    assert (got[:, :, 105] - after[:, :, 105]).abs().max() < 0.008  # the height step carries one tick of pelvis motion
    assert (follow_history(before, age, later) - before).abs().max() < 1e-6  # no revision: unchanged
    assert (follow_history(got, age, later) - got).abs().max() < 1e-6  # doing it twice changes nothing
    hold = told(old_cmd, torch.full((2, frames), 1.2))
    engaged = torch.cat((hold[:, :-2], told(new_cmd, 0.39 + age)[:, -2:]), 1)
    assert (follow_history(engaged, age, later) - engaged).abs().max() < 1e-6  # the hold's frames are another stroke
    after_strike = told(new_cmd, -0.30 + age)
    swapped = torch.cat((told(old_cmd, -0.30 + age)[:, :-3], after_strike[:, -3:]), 1)
    assert (follow_history(swapped, age, later) - swapped).abs().max() < 1e-6  # nothing is rewritten after the strike

    plain = actor(revised)
    old_state = {k: v for k, v in actor.state_dict().items() if k != "follow"}
    actor.load_state_dict(old_state)  # a checkpoint from before the flag existed
    assert not actor._follow_on and torch.equal(actor(revised), plain)
    actor.set_follow(True)
    assert torch.allclose(actor(revised), actor.forward(got), atol=1e-6) and not torch.allclose(actor(revised), plain)
    other = Actor(frames, (32, 32))
    other.load_state_dict(actor.state_dict())
    assert other._follow_on and torch.equal(other(revised), actor(revised))


def test_an_early_jump_of_the_strike_time_reads_as_a_new_announcement():
    """nets.restart_revised: the frames of a stroke taken before its clock jumped earlier (above the floor) get the hold's
    clock and nothing else changes; drift, a real announcement, a jump from under the floor and a later strike pass."""
    import torch
    from supermimic_hope.core.nets import OBS, RESTART_TTS, restart_revised

    frames, dt = 10, 0.02
    age = torch.arange(frames - 1, -1, -1, dtype=torch.float32) * dt
    x = 0.1 * torch.randn(1, frames, OBS, generator=torch.Generator().manual_seed(5))

    def told(clock):
        f = x.clone()
        f[0, :, 109] = torch.as_tensor(clock, dtype=torch.float32)
        return f

    # the Runner's steps of a 170 ms correction: 0.50 ... 0.40 | 0.32 | 0.24 | 0.17, 0.15
    chain = told([-1.56, -1.58, 0.50, 0.48, 0.46, 0.40, 0.32, 0.245, 0.172, 0.152])
    got = restart_revised(chain, 0.03, 0.24)
    assert torch.equal(got[..., :109], chain[..., :109])
    assert torch.allclose(got[0, :, 109], torch.tensor([-1.56, -1.58] + [RESTART_TTS] * 6 + [0.172, 0.152]))
    # ... and it stays so while the frames leave the history one by one
    later = restart_revised(told([0.46, 0.40, 0.32, 0.245, 0.172, 0.152, 0.132, 0.112, 0.092, 0.072]), 0.03, 0.24)
    assert torch.allclose(later[0, :, 109], torch.tensor([RESTART_TTS] * 4 + [0.172, 0.152, 0.132, 0.112, 0.092, 0.072]))
    last = restart_revised(told([0.245, 0.172, 0.152, 0.132, 0.112, 0.092, 0.072, 0.052, 0.032, 0.012]), 0.03, 0.24)
    assert torch.allclose(last[0, :, 109], torch.tensor([RESTART_TTS, 0.172, 0.152, 0.132, 0.112, 0.092, 0.072, 0.052, 0.032, 0.012]))
    for clock in (0.30 + 1.2 * age,  # the stream's drift, 4 ms per tick
                  torch.cat((torch.full((6,), -1.5), 0.30 + age[6:])),  # an announcement after a hold
                  torch.cat((torch.full((6,), 1.2), 0.30 + age[6:])),  # the first ball
                  torch.cat((0.30 + age[:6], 0.38 + age[6:])),  # a strike that moves later
                  torch.cat((0.17 + age[:7], 0.07 + age[7:])),  # a jump from under the floor (the hold's business)
                  -0.30 + age):  # after the strike
        f = told(clock)
        assert torch.equal(restart_revised(f, 0.03, 0.24), f), clock
    # chain=True: a correction in one step is read as it comes, one split over two ticks restarts, and the last pair of a chain
    # that is leaving the history still counts
    single = told(torch.cat((0.40 + age[:6], 0.34 + age[6:])))
    assert torch.equal(restart_revised(single, 0.03, 0.24, chain=True), single)
    got = restart_revised(chain, 0.03, 0.24, chain=True)
    assert torch.allclose(got[0, :, 109], torch.tensor([-1.56, -1.58] + [RESTART_TTS] * 6 + [0.172, 0.152]))
    leaving = restart_revised(told([0.32, 0.26, 0.24, 0.22, 0.20, 0.18, 0.16, 0.14, 0.12, 0.10]), 0.03, 0.20, chain=True)
    assert torch.allclose(leaving[0, :, 109], torch.tensor([RESTART_TTS, 0.26, 0.24, 0.22, 0.20, 0.18, 0.16, 0.14, 0.12, 0.10]))


def test_stance_turn_runs_slowly_inside_the_limit_and_ends_with_the_hold():
    cfg = TaskCfg(stance_turn_rate=0.05, stance_turn=0.2, stance_turn_limit=0.3, stance_turn_speed=0.1)
    dt, n = 0.02, 5
    yaw = torch.tensor([0.0, 0.0, 0.25, 0.0, 0.0])
    left = torch.zeros(n)
    hold = torch.tensor([True, True, True, False, True])
    start = torch.tensor([0.0, 0.0, 0.0, 0.0, 0.9])  # robots 0-3 draw a start, robot 4 does not
    far = torch.tensor([1.0, 0.0, 1.0, 1.0, 1.0])  # +0.2, -0.2, +0.2 (cut at the limit: +0.05), outside the hold, none
    step, left = stance_turn_step(yaw, left, hold, cfg, dt, start, far)
    assert torch.allclose(step, torch.tensor([0.002, -0.002, 0.002, 0.0, 0.0]))  # 0.1 rad/s
    assert torch.allclose(left, torch.tensor([0.198, -0.198, 0.048, 0.0, 0.0]))
    total = step.clone()
    for tick in range(150):  # no new start (rand = 1); robot 1 leaves its hold after 20 more ticks
        hold = torch.tensor([True, tick < 20, True, False, True])
        step, left = stance_turn_step(yaw + total, left, hold, cfg, dt, torch.ones(n), far)
        assert step.abs().max() <= 0.002 + 1e-9
        total += step
    assert torch.allclose(total, torch.tensor([0.2, -0.042, 0.05, 0.0, 0.0]), atol=1e-6)
    assert torch.equal(left, torch.zeros(n))
    # off by default
    step, left = stance_turn_step(yaw, torch.zeros(n), torch.ones(n, dtype=torch.bool), TaskCfg(), dt, torch.zeros(n), far)
    assert torch.equal(step, torch.zeros(n)) and torch.equal(left, torch.zeros(n))


def test_stance_turn_return_is_back_when_the_hold_ends():
    cfg = TaskCfg(stance_turn_rate=0.3, stance_turn=0.25, stance_turn_limit=0.35, stance_turn_speed=0.15,
                  stance_turn_return=True, stance_turn_stay_s=0.5)
    dt, n = 0.02, 4
    hold_s = torch.tensor([4.0, 2.0, 4.0, 0.6])  # robot 3: too short a hold for any turn
    draw = torch.tensor([1.0, 1.0, 0.0, 1.0])  # +0.25, +0.25 (cut to the room of a 2 s hold), -0.25
    yaw0 = torch.zeros(n)
    left, total, phase = torch.zeros(n), torch.zeros(n), torch.zeros(n, dtype=torch.long)
    peak, turned_for = torch.zeros(n), torch.zeros(n)
    for tick in range(210):
        remain = hold_s - tick * dt
        hold = remain > 0
        rand = torch.zeros(n) if tick == 0 else torch.ones(n)  # every robot draws a start at the first tick only
        step, left, total, phase = stance_turn_return_step(yaw0 + total, left, total, phase, hold, remain.clamp(min=0), cfg, dt, rand, draw)
        assert step.abs().max() <= 0.15 * dt + 1e-9
        peak = torch.maximum(peak, total.abs())
        turned_for += (total.abs() > 0.5 * peak.clamp(min=1e-6)).float() * dt * hold.float()
        if tick in (198, 98):  # the last tick of the 4 s / 2 s holds: back at the start
            k = [0, 2] if tick == 198 else [1]
            assert total[k].abs().max() < 0.15 * dt * 3, (tick, total)
    assert torch.allclose(peak[[0, 2]], torch.tensor([0.25, 0.25]), atol=1e-5)
    assert abs(float(peak[1]) - (2.0 - 0.5) * 0.5 * 0.15) < 0.004  # what a 2 s hold leaves room for
    assert float(peak[3]) == 0.0
    assert torch.equal(total, torch.zeros(n)) and torch.equal(left, torch.zeros(n)) and torch.equal(phase, torch.zeros(n, dtype=torch.long))


def test_push_force_ramps_lasts_and_ends_with_the_hold():
    cfg = TaskCfg(push_force_rate=1.0, push_force=(20.0, 60.0), push_force_s=(0.1, 3.0), push_force_above=(-0.1, 0.2), push_force_ramp_s=0.1)
    push = PushForce(3, "cpu", cfg, 0.02)
    hold = torch.tensor([True, True, False])
    # robot 0: the longest and largest push, straight back (angle pi), at the top; robot 1 draws no start; robot 2 is in a stroke
    first = torch.tensor([[0.0, 1.0, 1.0, 0.5, 1.0], [0.9, 0.5, 0.5, 0.0, 0.5], [0.0, 0.5, 0.5, 0.0, 0.5]])
    none = torch.ones(3, 5)
    sizes = []
    f, above = push.step(hold, first)
    sizes.append(f.clone())
    for _ in range(160):
        f, _ = push.step(hold, none)
        sizes.append(f.clone())
    x = torch.stack(sizes)[:, 0, 0]
    torch.testing.assert_close(x[:5], torch.tensor([-12.0, -24.0, -36.0, -48.0, -60.0]), atol=1e-4, rtol=0)  # the ramp in
    torch.testing.assert_close(x[5:146], torch.full((141,), -60.0), atol=1e-4, rtol=0)
    torch.testing.assert_close(x[146:151], torch.tensor([-48.0, -36.0, -24.0, -12.0, 0.0]), atol=1e-4, rtol=0)  # 150 ticks = 3 s
    assert float(torch.stack(sizes)[:, 1:].abs().max()) == 0.0 and float(torch.stack(sizes)[:, 0, 1].abs().max()) < 1e-4
    assert abs(float(above[0]) - 0.2) < 1e-6 and push.ticks == 150
    # a push ends with the hold, over one ramp
    push = PushForce(1, "cpu", cfg, 0.02)
    one = first[:1]
    for _ in range(20):
        push.step(torch.tensor([True]), one if push.left[0] == 0 else none[:1])
    out = torch.stack([push.step(torch.tensor([False]), none[:1])[0][0, 0] for _ in range(7)])
    torch.testing.assert_close(out, torch.tensor([-60.0, -48.0, -36.0, -24.0, -12.0, 0.0, 0.0]), atol=1e-4, rtol=0)
    # long pushes are small ones
    cfg = TaskCfg(push_force_rate=1.0, push_force=(5.0, 65.0), push_force_s=(0.1, 20.0), push_force_long=(3.0, 25.0))
    push = PushForce(2, "cpu", cfg, 0.02)
    draw = torch.tensor([[0.0, 1.0, 1.0, 0.0, 0.5], [0.0, 0.5, 1.0, 0.0, 0.5]])  # 20 s and 1.41 s, both at the top of their range
    for _ in range(6):
        f, _ = push.step(torch.tensor([True, True]), draw if push.left[0] == 0 else torch.ones(2, 5))
    torch.testing.assert_close(f[:, 0], torch.tensor([25.0, 65.0]), atol=1e-4, rtol=0)
    # what the dynamics model is told: the force in the root frame; a robot turned by 90 deg reads a push from its side
    s = torch.zeros(2, D.STATE)
    s[0, 3] = 1.0
    s[1, 3], s[1, 6] = math.cos(math.pi / 4), math.sin(math.pi / 4)
    w = PushForce.wrench(s, torch.tensor([[-50.0, 0.0], [-50.0, 0.0]]), torch.tensor([0.2, 0.2]))
    torch.testing.assert_close(w, torch.tensor([[-1.0, 0.0, 0.0, -1.0, 0.0], [0.0, 1.0, 0.0, 0.0, 1.0]]), atol=1e-6, rtol=0)


def test_dynamics_takes_an_outside_force_and_is_the_old_function_without_one():
    torch.manual_seed(0)
    old = D.Dynamics(ctx_dim=2, hidden=(16,))
    new = D.Dynamics(ctx_dim=2, hidden=(16,), wrench_dim=PushForce.WRENCH)
    state = dict(old.state_dict())
    w = state["net.0.weight"]
    state["net.0.weight"] = torch.cat((w, torch.zeros(w.shape[0], PushForce.WRENCH)), -1)  # as Trainer.load pads
    new.load_state_dict(state)
    s, q, ctx = random_state(4), torch.randn(4, D.NJ), torch.randn(4, 2)
    torch.testing.assert_close(new(s, q, ctx), old(s, q, ctx))
    torch.testing.assert_close(new(s, q, ctx, torch.randn(4, PushForce.WRENCH)), old(s, q, ctx))  # zero columns: no effect yet
    with torch.no_grad():
        new.net[0].weight[:, -PushForce.WRENCH:].normal_()
    assert float((new(s, q, ctx, torch.ones(4, PushForce.WRENCH)) - new(s, q, ctx)).abs().max()) > 1e-4


def test_clean_twin_is_the_frame_of_an_untilted_mocap_with_the_same_noise():
    """``frame(clean_twin=True)`` (tools/distill_tilt.py): the second frame differs from the first in the attitude columns
    only (gravity, heading), equals the frame of a tape without the attitude bias, and shares every noise draw."""
    from types import SimpleNamespace

    from supermimic_hope.core.task import FourStrokeTask, TaskCfg

    live = random_state(3, seed=1)
    task = SimpleNamespace(cfg=TaskCfg(), active=torch.ones(31), _mocap_noise=torch.full((3,), 0.002), _mocap_rpy_noise=torch.zeros(3))
    bias = torch.tensor([[0.0, 0.035, 0.0], [0.02, -0.03, 0.01], [0.0, 0.0, 0.0]])
    tape = dict(mocap_bias=torch.zeros(3, 3), mocap_rpy=bias, obs_tpos=torch.tensor([[0.5, -0.3, 1.0]] * 3),
                obs_tvel=torch.ones(3, 3), tts=torch.tensor([0.3, 0.3, 0.3]), idle=torch.zeros(3), q0=torch.zeros(3, 31),
                mocap_hold=torch.zeros(3), mocap_pose=live[:, :7])
    a_prev = torch.zeros(3, 31)
    frame, clean = FourStrokeTask.frame(task, live, a_prev, tape, noise=True, clean_twin=True)
    assert frame.shape == clean.shape == (3, 110)
    assert torch.equal(frame[:, :96], clean[:, :96]) and torch.equal(frame[:, 101:], clean[:, 101:])  # the same noise draws
    assert (frame[:2, 96:101] - clean[:2, 96:101]).abs().max() > 0.01 and torch.equal(frame[2], clean[2])
    unbiased = FourStrokeTask.frame(task, live, a_prev, dict(tape, mocap_rpy=torch.zeros(3, 3)), noise=False)
    assert torch.allclose(clean[:, 96:101], unbiased[:, 96:101], atol=1e-6)
    alone = FourStrokeTask.frame(task, live, a_prev, tape, noise=False)
    assert torch.allclose(alone[:, 96:101], frame[:, 96:101], atol=1e-6)  # the first frame is the ordinary one


def test_imu_tilt_takes_roll_and_pitch_from_this_tick_and_heading_and_place_from_the_mocap():
    """``imu_tilt`` in the tape (TaskCfg.imu_tilt_probability): gravity is the live attitude's - also while the mocap pose is
    late or held - heading and base position stay the mocap's; an episode without it is untouched; the episode's attitude
    bias and the IMU's wander tilt the gravity it reads, the clean twin is the calibrated mocap's frame; with an aged joint
    state the IMU sample is as old."""
    from types import SimpleNamespace

    from supermimic_hope.core.rotations import quat_mul, yaw_of
    from supermimic_hope.core.task import FourStrokeTask, TaskCfg

    live, old, held = random_state(4, seed=1), random_state(4, seed=2), random_state(4, seed=3)
    task = SimpleNamespace(cfg=TaskCfg(), active=torch.ones(31), _mocap_noise=torch.zeros(3), _mocap_rpy_noise=torch.zeros(3))
    base = dict(mocap_bias=torch.zeros(4, 3), mocap_rpy=torch.zeros(4, 3), obs_tpos=torch.tensor([[0.5, -0.3, 1.0]] * 4),
                obs_tvel=torch.ones(4, 3), tts=torch.full((4,), 0.3), idle=torch.zeros(4), q0=torch.zeros(4, 31),
                mocap_hold=torch.tensor([0.0, 0.0, 0.0, 1.0]), mocap_pose=held[:, :7],
                mocap_late=old[:, :7], mocap_lag=torch.tensor([3.0, 3.0, 0.0, 3.0]))
    tape = dict(base, imu_tilt=torch.tensor([1.0, 0.0, 1.0, 1.0]), imu_drift=torch.zeros(4, 3))
    a_prev = torch.zeros(4, 31)
    out = FourStrokeTask.frame(task, live, a_prev, tape, noise=False)
    mocap = FourStrokeTask.frame(task, live, a_prev, base, noise=False)  # the same tick read from the mocap alone
    none = dict(mocap_hold=torch.zeros(4))
    plain = {k: v for k, v in base.items() if k not in ("mocap_late", "mocap_lag")}
    from_live = FourStrokeTask.frame(task, live, a_prev, dict(plain, **none), noise=False)
    assert torch.allclose(out[[0, 2, 3], 96:99], from_live[[0, 2, 3], 96:99], atol=1e-6)  # gravity: this tick's, late or held or not
    assert not torch.allclose(out[[0, 3], 96:99], mocap[[0, 3], 96:99], atol=1e-3)
    assert torch.equal(out[:, :96], mocap[:, :96]) and torch.equal(out[:, 101:], mocap[:, 101:])  # place, target, the rest: the mocap's
    assert torch.equal(out[1], mocap[1])  # an episode on the mocap attitude is untouched
    assert torch.allclose(out[2], from_live[2], atol=1e-6)  # nothing late, nothing held: the live frame either way
    # heading: the mocap pose's (late for 0, held for 3), whatever the live heading is
    for i, pose in ((0, old), (3, held)):
        want = yaw_of(pose[i, 3:7])
        flat = torch.stack((want.cos(), want.sin()))
        assert torch.allclose(out[i, 99:101], flat, atol=1e-5) and not torch.allclose(from_live[i, 99:101], flat, atol=1e-3)
    # the bias and the wander tilt what is read; the twin is the calibrated mocap's frame of the tick
    bias = torch.tensor([[0.0, 0.03, 0.0]] * 4)
    drift = torch.tensor([[0.01, -0.02, 0.0]] * 4)
    biased, twin = FourStrokeTask.frame(task, live, a_prev, dict(tape, mocap_rpy=bias, imu_drift=drift), noise=True, clean_twin=True)
    only_bias = FourStrokeTask.frame(task, live, a_prev, dict(tape, mocap_rpy=bias), noise=True)
    assert torch.allclose(twin[:, 96:101], mocap[:, 96:101], atol=1e-6)  # (the other columns carry the tick's sensor noise)
    assert (biased[[0, 2, 3], 96:99] - only_bias[[0, 2, 3], 96:99]).abs().max() > 0.005 and torch.allclose(biased[1, 96:101], only_bias[1, 96:101], atol=1e-6)
    assert (only_bias[:, 96:99] - out[:, 96:99]).abs().max(-1).values.min() > 0.01
    quiet = FourStrokeTask.frame(task, live, a_prev, dict(tape, imu_drift=drift, noise_scale=torch.zeros(4)), noise=True)
    assert torch.allclose(quiet[:, 96:101], out[:, 96:101], atol=1e-6)  # a quiet world has no wander either
    assert torch.equal(FourStrokeTask.frame(task, live, a_prev, dict(tape, imu_drift=drift), noise=False), out)  # without noise: no wander
    # Unitree-style white noise on the gravity vector: the IMU's episodes only, inside +- the setting, none in a quiet world
    noisy_task = SimpleNamespace(cfg=TaskCfg(imu_gravity_noise=0.05), active=task.active, _mocap_noise=task._mocap_noise, _mocap_rpy_noise=task._mocap_rpy_noise)
    noisy = FourStrokeTask.frame(noisy_task, live, a_prev, tape, noise=True)
    err = (noisy[:, 96:99] - out[:, 96:99]).abs()
    assert err[[0, 2, 3]].max() <= 0.05 + 1e-6 and err[[0, 2, 3]].min(0).values.max() > 1e-4 and err[1].max() < 1e-6
    assert torch.allclose(noisy[:, 99:101], out[:, 99:101], atol=1e-6)  # the heading is the mocap's: untouched
    still = FourStrokeTask.frame(noisy_task, live, a_prev, dict(tape, noise_scale=torch.zeros(4)), noise=True)
    assert torch.allclose(still[:, 96:101], out[:, 96:101], atol=1e-6)
    assert torch.equal(FourStrokeTask.frame(noisy_task, live, a_prev, tape, noise=False), out)
    # aged state: the IMU sample is the gyro's, turned back by the rate over the age
    age = torch.tensor([0.010, 0.010, 0.0, 0.004])
    late = torch.cat((live[:, 10:13] * 0 + torch.tensor([0.0, 2.0, 0.0]), live[:, 13:]), -1)
    aged = FourStrokeTask.frame(task, live, a_prev, dict(tape, state_late=late, state_age=age), noise=False)
    back = live.clone()
    back[:, 3:7] = quat_mul(live[:, 3:7], quat_exp(torch.tensor([0.0, -2.0, 0.0]) * age[:, None]))
    assert torch.allclose(aged[[0, 3], 96:99], FourStrokeTask.frame(task, back, a_prev, dict(plain, **none), noise=False)[[0, 3], 96:99], atol=1e-6)
    assert (aged[0, 96:99] - out[0, 96:99]).abs().max() > 0.005 and torch.allclose(aged[2, 96:99], out[2, 96:99], atol=1e-6)
    assert TaskCfg().imu_tilt_probability == 0.0  # off by default


def test_step_rows_meet_their_racket_velocity_with_the_pelvis_moving():
    """``extra_step_root_velocity``: the strike joint velocities of the bank's step rows are re-solved so that the racket's
    velocity and its face's turning rate with the pelvis moving as the row's step clip does at the strike frame are the
    bank's with the pelvis at rest; stand rows, the poses and the other joints are untouched; a ``step_cross`` row takes the
    jam clip's pelvis."""
    from types import SimpleNamespace

    from supermimic_hope.core.task import NJ, RIGHT_ARM, STRIKE_FRAME, FourStrokeTask, TaskCfg

    torch.manual_seed(0)
    stroke = torch.tensor((2, 5, 8) + RIGHT_ARM)
    A, Bn, C = torch.randn(3, 10) * 0.4, torch.randn(3, 10) * 0.5, torch.randn(3, 6) * 0.5  # a linear arm on a moving base
    Bn[2] = 0.0  # the face has two freedoms
    up = torch.tensor([0.0, 0.0, 1.0])
    hold = torch.zeros(75)
    hold[3] = 1.0
    clip = hold.repeat(5, STRIKE_FRAME + 1, 1)
    clip[:, :, 7:13] = torch.randn(5, 1, 6) * 0.3  # each clip's pelvis velocity at the strike
    clip[:, :, 12] = 0.0  # (the linear face has no turn about its own normal)
    cols = torch.zeros(75, dtype=torch.bool)
    cols[13 + stroke] = cols[13 + NJ + stroke] = True
    offset, speed = torch.zeros(4, NJ), torch.zeros(4, NJ)
    offset[:, stroke], speed[:, stroke] = torch.randn(4, 10) * 0.3, torch.randn(4, 10) * 3.0
    was = speed.clone()
    kin = lambda s: (s[:, 13 + stroke], None, s[:, None, 10:13], (s[:, 13 + NJ + stroke], s[:, 7:13]))  # noqa: E731
    racket = lambda b, sign: (b[0] @ A.T, b[3][0] @ A.T + b[3][1] @ C.T, up + 0 * b[0] @ Bn.T + b[0] @ Bn.T)  # noqa: E731
    task = SimpleNamespace(cfg=TaskCfg(), hold_ref=hold, clip=clip, extra_q=offset, extra_dq=speed, stroke_joints=stroke, _stroke_cols=cols,
                           _jam_legs=4, _far_legs=None, wrist=0, kin=kin, racket=racket)
    family, cross = torch.tensor([1, 2, 3, 3]), torch.tensor([False, False, False, True])
    out = FourStrokeTask._root_velocity_fit(task, family, cross, torch.zeros(4))
    assert out["rows"] == 3
    assert torch.equal(speed[0], was[0])  # a stand row
    other = torch.ones(NJ, dtype=torch.bool)
    other[stroke] = False
    assert speed[:, other].abs().max() == 0  # waist and right arm only
    for i, legs in ((1, 2), (2, 3), (3, 4)):  # the step forehand's clip, the step backhand's, the jam clip
        twist = clip[legs, STRIKE_FRAME, 7:13]
        d = (speed[i] - was[i])[stroke]
        assert d.abs().max() > 1e-3
        assert torch.allclose(speed[i, stroke] @ A.T + twist @ C.T, was[i, stroke] @ A.T, atol=3e-3)  # the racket's velocity
        normal = up + offset[i, stroke] @ Bn.T
        assert torch.allclose((d @ Bn.T)[:2], -torch.cross(twist[3:], normal, dim=-1)[:2], atol=3e-2)  # the face's turning rate
