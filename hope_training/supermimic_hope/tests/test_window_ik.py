"""Regression checks for differentiating the motion and scoring timing perturbations."""

import sys
from pathlib import Path
import numpy as np
import torch

package = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(package), str(package / "tools/supergate")]
from landing_window import BallWindow
from supermimic_hope.core.stroke_window import CENTERS, basis


def test_spline_rate_matches_the_position_through_every_join():
    centers = np.array(CENTERS)
    time = np.arange(-0.25, 0.251, 0.001)
    b, v, a = basis(time, centers, np.maximum)
    step = 1e-6
    b1, v1, _ = basis(time + step, centers, np.maximum)
    b0, v0, _ = basis(time - step, centers, np.maximum)
    np.testing.assert_allclose((b1 - b0) / (2 * step), v, atol=1e-7)
    np.testing.assert_allclose((v1 - v0) / (2 * step), a, atol=0.01)
    tb, tv, ta = basis(torch.tensor(time), torch.tensor(centers), torch.clamp_min)
    for left, right in zip((b, v, a), (tb, tv, ta)):
        np.testing.assert_allclose(left, right.numpy(), atol=1e-10)
    assert not np.any(b[abs(time) > 0.241])


def test_shifted_flights_intersect_at_distinct_positions_and_misses_remain_visible():
    t = np.arange(-0.075, 0.076, 0.005)
    point = np.array([0.0, 0.0, 1.1])
    vin = np.array([-3.0, 0.5, 1.0])
    v = np.array([2.0, 0.0, 0.0])
    n = np.array([1.0, 0.0, 0.0])
    ball = BallWindow.from_command(point, v, n, vin, np.zeros(3))
    p = (point + t[:, None] * v)[None]
    nn = np.broadcast_to(n, p.shape)
    xy, radial, plane, hit = ball.evaluate(t, p, nn)
    assert hit.shape == (1, 5) and hit.all() and np.max(abs(plane)) < 1e-9
    assert np.isfinite(xy).all() and np.linalg.norm(xy[0, 0] - xy[0, 2]) > 0.003
    offset = p.copy()
    offset[:, :, 1] += 0.25
    _, _, _, hit = ball.evaluate(t, offset, nn)
    assert not hit.any()
    assert np.linalg.norm(ball.residual(t, offset, nn)) > np.linalg.norm(ball.residual(t, p, nn))


def test_policy_cost_backpropagates_through_follow_through_and_skips_broken_clocks():
    from types import SimpleNamespace
    from supermimic_hope.core.landing_timing import trajectory_penalties

    task = SimpleNamespace(
        dt=0.02,
        cfg=SimpleNamespace(landing_timing_weight=2.0, landing_timing_drift_m=0.1, landing_timing_aim_m=0.3),
        kin=lambda s: s,
        racket=lambda s, sign: (s[:, :3], None, s[:, 3:]),
    )
    t = torch.arange(16, dtype=torch.double) * task.dt - 0.06
    pos = torch.tensor([0.0, 0.0, 1.1], dtype=t.dtype)
    vel = torch.tensor([2.0, 0.0, 0.0], dtype=t.dtype)
    n = torch.tensor([1.0, 0.0, 0.0], dtype=t.dtype)
    vin = torch.tensor([-3.0, 0.5, 1.0], dtype=t.dtype)
    p = pos + t[:, None] * vel
    p[:, 2] += 3 * t.square()
    states = torch.cat((p, n.expand_as(p)), -1).repeat(2, 1, 1).requires_grad_()
    clock = -t.repeat(2, 1)
    clock[:, 9:] = clock[:, :7].clone()
    tape = dict(
        tts=clock,
        family=torch.zeros_like(clock),
        in_hold=torch.zeros_like(clock),
        sign=torch.ones_like(clock),
    )
    tape["in_hold"][1, 2] = 1
    for key, val in (("tpos", pos), ("tvel", vel), ("vin", vin), ("spin", vel * 0)):
        tape[key] = val.expand(2, len(t), 3)
    penalty = trajectory_penalties(task, states, tape)
    torch.testing.assert_close(penalty, trajectory_penalties(task, states, tape, compact=True))
    assert penalty.nonzero().tolist() == [[0, 5], [0, 14], [1, 14]]
    grad = torch.autograd.grad(penalty[0, 5], states)[0][0, :7, :3]
    early, late = grad[:3], grad[4:]
    assert torch.isfinite(early).all() and torch.isfinite(late).all()
    assert early.norm() > 0 and late.norm() > 0
    # One incomplete window at either boundary is excluded from both learner and collector.
    assert not trajectory_penalties(task, states[:, :6], {k: v[:, :6] for k, v in tape.items()}).any()


def test_landing_cost_measures_displacement_per_timing_tick():
    from supermimic_hope.core.landing_timing import ARRIVAL_OFFSETS, landing_residual

    shifts = torch.tensor(ARRIVAL_OFFSETS, dtype=torch.double)
    zeros = torch.zeros(1, len(shifts), dtype=shifts.dtype)
    aim = torch.zeros(1, 2, dtype=shifts.dtype)
    linear = torch.stack((5 * shifts, torch.zeros_like(shifts)), dim=-1)[None]

    # 10 cm per 20 ms on either side costs one at both distances.
    def cost(xy):
        return landing_residual(xy, zeros, zeros, aim, shifts=shifts).square().sum()

    torch.testing.assert_close(cost(linear), torch.ones((), dtype=shifts.dtype))
    curved = linear.clone()
    curved[:, -1] += torch.tensor([0.2, 0.0])
    assert cost(curved) > cost(linear)
    curved.requires_grad_()
    (gradient,) = torch.autograd.grad(cost(curved), curved)
    assert gradient[0, -1, 0] > 0 and gradient[0, 0, 0] < 0


def test_range_cost_reserves_the_next_control_tick_in_either_direction():
    from supermimic_hope.core.stroke_window import projected_range_excess

    q = torch.tensor([0.97, -0.97, 0.97, -0.97], dtype=torch.double, requires_grad=True)
    qd = torch.tensor([1.0, -1.0, -1.0, 1.0], dtype=q.dtype, requires_grad=True)
    result = projected_range_excess(q, qd, -1.0, 1.0, 0.02, 0.02, torch.clamp_min)
    torch.testing.assert_close(result, torch.tensor([0.01, -0.01, 0.0, 0.0], dtype=q.dtype))
    (g,) = torch.autograd.grad(result.square().sum(), qd)
    assert g[0] > 0 and g[1] < 0 and not g[2:].any()


def test_follow_through_envelope_preserves_contact_and_has_smooth_endpoints():
    from supermimic_hope.core.stroke_window import recovery_phase

    t = torch.tensor([-0.02, 0.0, 0.04, 0.12, 0.20, 0.50], dtype=torch.float64, requires_grad=True)
    w = recovery_phase(t)
    torch.testing.assert_close(w, torch.tensor([0, 0, 0, .5, 1, 1], dtype=t.dtype))
    grad = torch.autograd.grad(w.sum(), t)[0]
    assert grad[3] > 0 and torch.all(grad[[0, 1, 2, 4, 5]].abs() < 1e-10)


def test_mesh_bias_moves_each_shift_independently_and_preserves_nominal():
    t = np.arange(-0.075, 0.076, 0.005)
    p = np.array([0.0, 0.0, 1.1])
    vel = np.array([2.0, 0.0, 0.0])
    n = np.array([1.0, 0.0, 0.0])
    vin = np.array([-3.0, 0.2, 1.0])
    args = (p, vel, n, vin, np.zeros(3))
    bias = np.array([[.05, -.02], [.02, -.01], [0., 0.], [-.06, .01], [-.09, .04]])
    trace = (t, (p + t[:, None] * vel)[None], np.broadcast_to(n, (1, len(t), 3)))
    old = BallWindow.from_command(*args).evaluate(*trace)
    new = BallWindow.from_command(*args, mesh_bias=bias).evaluate(*trace)
    np.testing.assert_allclose(new[0] - old[0], bias[None], atol=1e-12)
    for i in (1, 2, 3):
        np.testing.assert_array_equal(new[i], old[i])
