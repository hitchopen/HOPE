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
    assert hit.all() and np.max(abs(plane)) < 1e-9
    assert np.isfinite(xy).all() and np.linalg.norm(xy[0, 0] - xy[0, 2]) > 0.003
    offset = p.copy()
    offset[:, :, 1] += 0.25
    _, _, _, hit = ball.evaluate(t, offset, nn)
    assert not hit.any()
    assert np.linalg.norm(ball.residual(t, offset, nn)) > np.linalg.norm(ball.residual(t, p, nn))
