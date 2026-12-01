"""Check a fitted teacher against the racket mesh at arbitrary ball arrival times."""

import argparse
import hashlib
import json
from pathlib import Path

import mujoco
import numpy as np
import torch
from scipy.interpolate import CubicSpline

from build_window_adapter import ASSETS, clip_states
from build_direct_window import sample, task_for
from supermimic_hope import a3
from supermimic_hope.core.stroke_window import CENTERS, STROKE_JOINTS
from supermimic_hope.core.task import paddle_contact
from window_ik import WindowIK
from build_questions import Racket
from supermimic_hope.core.landing_timing import contact_landings


def acceleration(v, spin):
    return (
        np.array([0.0, 0.0, -9.81])
        - 0.12453915600992894 * np.linalg.norm(v, axis=-1, keepdims=True) * v
        + 0.00379260504480258 * np.cross(spin, v)
    )


def fly(points, velocities, spins, net_x):
    """First downward crossing of the table plane and clearance over the net."""
    p, v, w = points, velocities, spins
    xy = np.full((len(p), 2), np.nan)
    live = np.ones(len(p), bool)
    cleared = np.zeros_like(live)
    dt = 0.002
    for _ in range(600):
        v1 = v + dt * acceleration(v + 0.5 * dt * acceleration(v, w), w)
        p1 = p + 0.5 * dt * (v + v1)
        net = live & (p[:, 0] < net_x) & (p1[:, 0] >= net_x)
        u = (net_x - p[net, 0]) / (p1[net, 0] - p[net, 0])
        cleared[net] = p[net, 2] + u * (p1[net, 2] - p[net, 2]) > 0.76 + 0.1525 + 0.02
        land = live & (p[:, 2] >= 0.78) & (p1[:, 2] < 0.78)
        u = (p[land, 2] - 0.78) / (p[land, 2] - p1[land, 2])
        xy[land] = p[land, :2] + u[:, None] * (p1[land, :2] - p[land, :2])
        live[land] = False
        if not live.any():
            break
        p, v = p1, v1
    legal = cleared & (xy[:, 0] > net_x) & (xy[:, 0] < net_x + 1.37) & (np.abs(xy[:, 1]) < 0.7625)
    return xy, legal


def score(t, states, family, centers, incoming, spins, shifts, net_x, *, paired=None):
    model = mujoco.MjModel.from_xml_path(str(a3.GATE3_XML))
    data = mujoco.MjData(model)
    site = model.site(a3.RACKET_SITE).id
    blade = model.geom("right_racket_collision").id
    ball = model.geom("gate3_ball_collision").id
    ball_q = model.jnt_qposadr[model.body_jntadr[model.geom_bodyid[ball]]]
    joint_q = model.jnt_qposadr[[model.joint(name).id for name in a3.JOINTS]]
    grid = np.arange(-75, 76) * 0.001
    ages = grid[None] - shifts[:, None]
    contacts, indices = [], []
    for i, state in enumerate(states):
        pose = np.concatenate((state[:, :7], state[:, 13:44]), axis=1).astype(float)
        for k in range(1, len(pose)):
            if pose[k - 1, 3:7] @ pose[k, 3:7] < 0:
                pose[k, 3:7] *= -1
        pose = CubicSpline(t, pose, axis=0)(grid)
        pose[:, 3:7] /= np.linalg.norm(pose[:, 3:7], axis=-1, keepdims=True)
        q = np.tile(model.qpos0, (len(grid), 1))
        q[:, :7], q[:, joint_q] = pose[:, :7], pose[:, 7:]
        a = acceleration(incoming[i], spins[i])
        pos = centers[i] + ages[..., None] * incoming[i] + 0.5 * ages[..., None] ** 2 * a
        touched = np.zeros(len(shifts), bool)
        for k in range(1, len(grid) - 1):
            data.qpos[:] = q[k]
            mujoco.mj_kinematics(model, data)
            middle = data.site_xpos[site].copy()
            normal = data.site_xmat[site].reshape(3, 3)[:, 1].copy() * (1 if family[i] % 2 == 0 else -1)
            for j in np.flatnonzero(~touched & (np.linalg.norm(pos[:, k] - middle, axis=-1) < 0.13)):
                point = pos[j, k]
                data.qpos[ball_q : ball_q + 3] = point
                mujoco.mj_kinematics(model, data)
                pair = np.zeros(6)
                if mujoco.mj_geomDistance(model, data, ball, blade, 0.15, pair) > 0:
                    continue
                touched[j] = True
                if (point - middle) @ normal <= 0:
                    continue
                jac = np.empty((3, model.nv))
                mujoco.mj_comPos(model, data)
                mujoco.mj_jac(model, data, jac, None, pair[3:], model.site_bodyid[site])
                dq = np.empty(model.nv)
                mujoco.mj_differentiatePos(model, dq, 0.002, q[k - 1], q[k + 1])
                contacts.append((point, incoming[i] + ages[j, k] * a, spins[i], jac @ dq, normal))
                indices.append((i, j))
            if touched.all():
                break
    xy = np.full((len(states), len(shifts), 2), np.nan)
    legal = np.zeros(xy.shape[:2], bool)
    if contacts:
        point, vin, spin, vel, normal = (
            torch.as_tensor(np.stack(c), dtype=torch.double) for c in zip(*contacts)
        )
        vo, wo = paddle_contact(vin, vel, normal, spin, with_spin=True)
        xy[tuple(zip(*indices))], legal[tuple(zip(*indices))] = fly(
            point.numpy(), vo.numpy(), wo.numpy(), net_x
        )
    if paired is not None:
        use = abs(t) <= 0.06001
        st = torch.as_tensor(states[:, use])
        b, k = st.shape[:2]
        sign = torch.as_tensor(np.where(family % 2 == 0, 1, -1)).repeat_interleave(k)
        p, n, _ = Racket()(st.flatten(0, 1), sign)
        analytic, _, _, hit = contact_landings(
            torch.as_tensor(t[use]), p.reshape(b, k, 3).double(), n.reshape(b, k, 3).double(),
            *(torch.as_tensor(v, dtype=torch.double) for v in (centers, incoming, spins, shifts)))
        paired.update(analytic=analytic.numpy(), hit=hit.numpy(), xy=xy, legal=legal,
                      family=family, offsets_s=shifts)
    mid = len(shifts) // 2
    out = {}
    for offset in range(1, mid + 1):
        j = [mid - offset, mid + offset]
        good = legal[:, [*j, mid]].all(1)
        drift = np.linalg.norm(xy[:, j] - xy[:, mid, None], axis=-1).max(1)
        ms = str(round(shifts[mid + offset] * 1000))
        out[ms] = dict(
            n=len(states),
            legal3=int(good.sum()),
            robust20=int((good & (drift <= 0.20)).sum()),
            robust10=int((good & (drift <= 0.10)).sum()),
            median_drift_m=float(np.median(drift[good])) if good.any() else None,
        )
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--adapter", type=Path, required=True)
    parser.add_argument("--assets", type=Path, default=ASSETS)
    parser.add_argument("--direct-bank", type=Path)
    parser.add_argument(
        "--per-family", type=int, default=64, help="maximum number of adapter rows per stroke family"
    )
    parser.add_argument("--seed", type=int, default=712)
    parser.add_argument("--notice", type=float, default=0.40)
    parser.add_argument("--net-x", type=float, required=True, help="net plane in the same frame as the bank")
    parser.add_argument("--offset-ms", type=int, nargs="+", default=[10, 20, 30, 40])
    parser.add_argument("--pairs-out", type=Path, help="write analytic and finite-mesh landings for calibration")
    args = parser.parse_args()
    if args.per_family < 1 or not np.isfinite(args.net_x):
        parser.error("provide a positive sample size and a finite net position")
    ms = sorted(set(args.offset_ms))
    if not ms or ms[0] <= 0 or ms[-1] > 40:
        parser.error("offset magnitudes must be between 1 and 40 ms")
    shifts = np.array([-x for x in reversed(ms)] + [0] + ms) * 0.001
    bank_path = args.direct_bank or args.assets / "physical_tuple_bank.npz"
    with np.load(args.adapter) as fit, np.load(bank_path) as bank:
        fitted_ids = fit["ids"]
        source = args.assets / "reference_adapter.npz"
        if args.direct_bank:
            families = bank["family"][fitted_ids]
        else:
            with np.load(source) as original:
                families = original["family"][fitted_ids]
        rng = np.random.default_rng(args.seed)
        groups = [np.flatnonzero(families == f) for f in np.unique(families)]
        if not groups:
            parser.error("the adapter contains no fitted rows")
        selected = np.sort(
            np.concatenate([rng.choice(g, min(len(g), args.per_family), replace=False) for g in groups])
        )
        ids, family = fitted_ids[selected], families[selected]
        if args.direct_bank:
            notice = round(args.notice / 0.02)
            if notice not in fit["ticks"] or not np.isclose(notice * 0.02, args.notice):
                parser.error("the adapter does not contain the requested notice tick")
            task = task_for(bank_path, args.assets, len(ids), WindowIK().m, args.adapter)
            ticks = np.arange(-10, 11)
            states = sample(task, np.searchsorted(np.flatnonzero(bank["qualified"]), ids), ticks, notice)
            t = ticks * 0.02
        else:
            for key, path in (("bank_hash", bank_path), ("adapter_hash", source)):
                if str(fit[key]) != hashlib.sha256(path.read_bytes()).hexdigest():
                    parser.error(f"mismatched source file {path}")
            with np.load(source) as original:
                t, task, get_states = clip_states(
                    args.assets, family, original["delta_q"][ids], original["delta_dq"][ids]
                )
            if not (
                np.allclose(fit["minimum_lead"], task.cfg.minimum_lead)
                and np.allclose(fit["complete_lead"], task.cfg.complete_lead)
            ):
                parser.error("clip clock differs from the fitted adapter")
            # Row zero is the loader's reserved fallback.
            coeff = torch.tensor(fit["coeff"][selected])
            task.window_coeff = torch.cat((torch.zeros_like(coeff[:1]), coeff))
            task.bank_rows = len(ids)
            task.window_index = 1 + torch.arange(len(ids))
            task.window_centers = torch.tensor(CENTERS)
            task.window_joints = torch.tensor(STROKE_JOINTS)
            states = get_states()
        paired = {"ids": ids} if args.pairs_out else None
        report = score(
            t,
            states,
            family,
            bank["target_position_offset"][ids],
            bank["incoming_velocity"][ids],
            bank["incoming_spin"][ids],
            shifts,
            args.net_x,
            paired=paired,
        )
        if paired is not None:
            np.savez_compressed(args.pairs_out, **paired)
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
