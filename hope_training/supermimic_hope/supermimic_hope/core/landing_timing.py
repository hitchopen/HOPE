"""First contact and horizontal landing sensitivity of a continuous stroke."""

import json
import math
from pathlib import Path

import numpy as np

import torch
from torch.nn import functional as F


def launch_landing(point, incoming, spin, velocity, normal):
    from .task import flight_landing, paddle_contact

    vectors = torch.broadcast_tensors(point, incoming, spin, velocity, normal)
    shape = vectors[0].shape
    point, incoming, spin, velocity, normal = [x.reshape(-1, 3) for x in vectors]
    vo, wo = paddle_contact(incoming, velocity, normal, spin, with_spin=True)
    return flight_landing(point, vo, wo).reshape(*shape[:-1], 2)


def contact_landings(t, p, n, center, incoming, spin, shifts, radius=0.02, blade_radius=0.085, dt=None):
    """B strokes x K incoming flight delays. All vectors use the same world frame.
    t is the stroke sampling grid in seconds. dt is supplied for uniform training grids.
    """
    n = F.normalize(n, dim=-1, eps=1e-9)
    age = t[None, :] - shifts[:, None]
    gravity = torch.zeros_like(center)
    gravity[:, 2] = -9.81
    accel = gravity - 0.12453915600992894 * incoming.norm(dim=-1, keepdim=True) * incoming
    accel = accel + 0.00379260504480258 * torch.cross(spin, incoming, dim=-1)
    ball = center[:, None, None] + age[..., None] * incoming[:, None, None]
    ball = ball + 0.5 * age.square()[..., None] * accel[:, None, None]
    dist = ((ball - p[:, None]) * n[:, None]).sum(-1) - radius
    down = (dist[..., :-1] >= 0) & (dist[..., 1:] < 0)
    crossed = down.any(-1)
    k = torch.where(crossed, down.int().argmax(-1), dist[..., :-1].abs().argmin(-1))
    d0 = dist.gather(-1, k[..., None]).squeeze(-1)
    d1 = dist.gather(-1, (k + 1)[..., None]).squeeze(-1)
    den = d0 - d1
    frac = (d0 / torch.where(den.abs() > 1e-8, den, torch.ones_like(den))).clamp(0, 1)
    age = torch.lerp(t[k], t[k + 1], frac) - shifts
    batch = torch.arange(len(p), device=p.device)[:, None]

    def interp(v):
        return torch.lerp(v[batch, k], v[batch, k + 1], frac[..., None])

    nn = F.normalize(interp(n), dim=-1, eps=1e-9)
    ball = (
        center[:, None] + age[..., None] * incoming[:, None] + 0.5 * age.square()[..., None] * accel[:, None]
    )
    rel = ball - interp(p)
    tangent = rel - nn * (rel * nn).sum(-1, keepdim=True)
    radial = tangent.norm(dim=-1)
    spacing = dt if dt is not None else (t,)
    (dp,) = torch.gradient(p, spacing=spacing, dim=(1,), edge_order=2)
    (dn,) = torch.gradient(n, spacing=spacing, dim=(1,), edge_order=2)
    omega = torch.cross(nn, interp(dn), dim=-1)
    surface = interp(dp) + torch.cross(omega, tangent, dim=-1)
    xy = launch_landing(ball, incoming[:, None] + age[..., None] * accel[:, None], spin[:, None], surface, nn)
    gap = torch.where(crossed, torch.zeros_like(d0), torch.lerp(d0, d1, frac))
    return xy, radial, gap, crossed & (radial <= blade_radius)


# Sample the central timing error and its tails without making a 40 ms miss
# count four times as much as a 20 ms miss solely because of its duration.
ARRIVAL_TICK_S = 0.02
ARRIVAL_OFFSETS = tuple(i * ARRIVAL_TICK_S for i in range(-2, 3))
TIMING_WINDOW_FRAMES = len(ARRIVAL_OFFSETS) + 2  # one velocity neighbour outside each tail


def load_drift_calibration(path):
    data = json.loads(Path(path).read_text())
    bias = np.asarray(data["bias_m"], dtype=float)
    if (data.get("version") != 1 or tuple(data["offsets_s"]) != ARRIVAL_OFFSETS
            or bias.shape != (4, 5, 2) or not np.isfinite(bias).all() or np.any(bias[:, 2] != 0)):
        raise ValueError("invalid mesh drift calibration")
    return bias


def landing_residual(
    xy, radial, gap, aim, middle=None, drift_m=0.10, aim_m=0.30, blade_radius=0.085, shifts=None
):
    """Least-squares residual shared by the teacher IK and policy learner."""
    if middle is None:
        middle = xy.shape[1] // 2
    other = torch.cat((xy[:, :middle], xy[:, middle + 1 :]), dim=1)
    drift = (other - xy[:, middle, None]) / (drift_m * math.sqrt(other.shape[1]))
    if shifts is not None:
        nonzero = torch.cat((shifts[:middle], shifts[middle + 1 :]))
        drift = drift * (ARRIVAL_TICK_S / nonzero.abs())[None, :, None]
    target = (xy[:, middle] - aim) / aim_m
    edge = (radial - (blade_radius - 0.012)).clamp_min(0) / (0.015 * math.sqrt(xy.shape[1]))
    return torch.cat((drift.flatten(1), target, edge, gap / 0.015), dim=-1)


TIMING_FIELDS = ("tts", "in_hold", "family", "tpos", "tvel", "vin", "spin", "sign")


def trajectory_penalties(task, states, tape, compact=False):
    """Charge a completed contact window once, on its last transition.

    Static shapes support captured updates. Collection can omit unused slots.
    Complete monotone strike clocks cannot overlap.
    """
    batch, length = states.shape[:2]
    penalties = states.new_zeros(batch, length - 1)
    width = TIMING_WINDOW_FRAMES
    center_tick = width // 2
    if length < width:
        return penalties
    step = torch.arange(width, device=states.device)
    time = (step - center_tick).to(states.dtype) * task.dt
    clocks = tape["tts"].unfold(1, width, 1)
    family = tape["family"].unfold(1, width, 1)
    valid = ((clocks + time).abs() < 1e-5).all(-1) & (family == family[..., :1]).all(-1)
    valid &= (tape["in_hold"].unfold(1, width, 1) < 0.5).all(-1)
    if compact:
        row, start = valid.nonzero(as_tuple=True)
        if not row.numel():
            return penalties
        use = valid[row, start]
    else:
        groups = F.pad(valid, (0, (-valid.shape[1]) % width)).reshape(batch, -1, width)
        block = torch.arange(groups.shape[1], device=states.device) * width
        start = (groups.int().argmax(-1) + block).flatten()
        row = torch.arange(batch, device=states.device).repeat_interleave(groups.shape[1])
        use = groups.any(-1).flatten()
    indices = start[:, None] + step
    # Supply a finite, well-conditioned shot to inactive static slots. Their cost and gradient are zero.
    q = states[row[:, None], indices]
    nominal = start + center_tick
    sign = tape["sign"][row, nominal]
    p, _, n = task.racket(task.kin(q.flatten(0, 1)), sign.repeat_interleave(width))
    p, n = p.reshape(-1, width, 3), n.reshape(-1, width, 3)
    pos, vel, vin, spin = [tape[key][row, nominal] for key in ("tpos", "tvel", "vin", "spin")]
    vec = lambda x, fallback: torch.where(use[:, None], x, torch.zeros_like(x) + fallback)
    ez = torch.zeros_like(pos)
    ez[:, 2] = 1.1
    ex = torch.zeros_like(pos)
    ex[:, 0] = 1.0
    pos, vel, vin, spin = vec(pos, ez), vec(vel, 2 * ex), vec(vin, -3 * ex), vec(spin, 0.0)
    p = torch.where(use[:, None, None], p, ez[:, None] + 2 * time[:, None] * ex[:, None])
    n = torch.where(use[:, None, None], n, ex[:, None])
    aim = launch_landing(pos, vin, spin, vel, F.normalize(vel, dim=-1, eps=1e-9))
    if "timing_aim" in tape:
        requested = tape["timing_aim"][row, nominal]
        aim = torch.where(torch.isfinite(requested).all(-1, keepdim=True), requested, aim)
    mid = len(ARRIVAL_OFFSETS) // 2
    shifts = (
        torch.arange(len(ARRIVAL_OFFSETS), device=states.device, dtype=states.dtype) - mid
    ) * ARRIVAL_TICK_S
    xy, radial, gap, _ = contact_landings(time, p, n, pos, vin, spin, shifts, dt=task.dt)
    bias = getattr(task, "mesh_drift", None)
    if bias is not None:
        xy = xy + bias[tape["family"][row, nominal].long()]
    cost = (
        landing_residual(
            xy,
            radial,
            gap,
            aim,
            middle=mid,
            drift_m=task.cfg.landing_timing_drift_m,
            aim_m=task.cfg.landing_timing_aim_m,
            shifts=shifts,
        )
        .square()
        .sum(-1)
    )
    # A monotone soft saturation keeps large misses on the scale of the other strike rewards.
    weighted = task.dt * task.cfg.landing_timing_weight * (cost / (1 + cost))
    return penalties.index_put((row, start + width - 2), torch.where(use, weighted, 0.0), accumulate=True)
