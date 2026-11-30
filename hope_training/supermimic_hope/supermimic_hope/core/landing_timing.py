"""First contact and horizontal landing sensitivity of a continuous stroke."""

import math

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


def landing_residual(xy, radial, gap, aim, middle=1, drift_m=0.10, aim_m=0.30, blade_radius=0.085):
    """Least-squares residual shared by the teacher IK and policy learner."""
    other = torch.cat((xy[:, :middle], xy[:, middle + 1 :]), dim=1)
    drift = (other - xy[:, middle, None]) / (drift_m * math.sqrt(other.shape[1]))
    target = (xy[:, middle] - aim) / aim_m
    edge = (radial - (blade_radius - 0.012)).clamp_min(0) / (0.015 * math.sqrt(xy.shape[1]))
    return torch.cat((drift.flatten(1), target, edge, gap / 0.015), dim=-1)


TIMING_FIELDS = ("tts", "in_hold", "family", "tpos", "tvel", "vin", "spin", "sign")


def trajectory_penalties(task, states, tape, compact=False):
    """Charge a completed five-frame contact window once, on its last transition.

    Static shapes support captured updates. Collection can omit unused slots.
    No two complete five-frame clocks can start within four frames of each other.
    """
    batch, length = states.shape[:2]
    penalties = states.new_zeros(batch, length - 1)
    if length < 5:
        return penalties
    step = torch.arange(5, device=states.device)
    time = (step - 2).to(states.dtype) * task.dt
    clocks = tape["tts"].unfold(1, 5, 1)
    family = tape["family"].unfold(1, 5, 1)
    valid = ((clocks + time).abs() < 1e-5).all(-1) & (family == family[..., :1]).all(-1)
    valid &= (tape["in_hold"].unfold(1, 5, 1) < 0.5).all(-1)
    if compact:
        row, start = valid.nonzero(as_tuple=True)
        if not row.numel():
            return penalties
        use = valid[row, start]
    else:
        groups = F.pad(valid, (0, (-valid.shape[1]) % 5)).reshape(batch, -1, 5)
        block = torch.arange(groups.shape[1], device=states.device) * 5
        start = (groups.int().argmax(-1) + block).flatten()
        row = torch.arange(batch, device=states.device).repeat_interleave(groups.shape[1])
        use = groups.any(-1).flatten()
    indices = start[:, None] + step
    # Supply a finite, well-conditioned shot to inactive static slots. Their cost and gradient are zero.
    q = states[row[:, None], indices]
    nominal = start + 2
    sign = tape["sign"][row, nominal]
    p, _, n = task.racket(task.kin(q.flatten(0, 1)), sign.repeat_interleave(5))
    p, n = p.reshape(-1, 5, 3), n.reshape(-1, 5, 3)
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
    shifts = torch.arange(-1, 2, device=states.device, dtype=states.dtype) * 0.02
    xy, radial, gap, _ = contact_landings(time, p, n, pos, vin, spin, shifts, dt=task.dt)
    cost = (
        landing_residual(
            xy, radial, gap, aim, drift_m=task.cfg.landing_timing_drift_m, aim_m=task.cfg.landing_timing_aim_m
        )
        .square()
        .sum(-1)
    )
    # A monotone soft saturation keeps large misses on the scale of the other strike rewards.
    weighted = task.dt * task.cfg.landing_timing_weight * (cost / (1 + cost))
    return penalties.index_put((row, start + 3), torch.where(use, weighted, 0.0), accumulate=True)
