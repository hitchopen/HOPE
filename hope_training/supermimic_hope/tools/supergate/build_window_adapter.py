"""Fit a window correction per qualified clip-bank row; omit --per-family for all rows."""

import argparse, hashlib, sys
from pathlib import Path
import numpy as np
import torch

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from build_questions import ASSETS
from supermimic_hope.core.task import FourStrokeTask, TaskCfg, FAMILIES, RIGHT_ARM, STRIKE_FRAME
from supermimic_hope.core.rotations import quat_to_matrix
from window_ik import WindowIK, Cost
from landing_window import BallWindow
from supermimic_hope.core.landing_timing import ARRIVAL_OFFSETS, load_drift_calibration


def clip_states(assets, family, q, dq):
    task = object.__new__(FourStrokeTask)
    task.cfg = TaskCfg()
    task.T = torch.tensor(task.cfg.minimum_lead)
    task.L = torch.tensor(task.cfg.complete_lead)
    task.extra = None
    task.arm = torch.tensor(RIGHT_ARM)
    clips = []
    for name in FAMILIES:
        with np.load(assets / (name + ".npz")) as c:
            rot = torch.tensor(c["body_quat_w"][:, 0])
            omega = (
                quat_to_matrix(rot).transpose(-1, -2) @ torch.tensor(c["body_ang_vel_w"][:, 0])[..., None]
            )[..., 0]
            clips.append(
                torch.cat(
                    [
                        torch.tensor(c["body_pos_w"][:, 0]),
                        rot,
                        torch.tensor(c["body_lin_vel_w"][:, 0]),
                        omega,
                        torch.tensor(c["joint_pos"]),
                        torch.tensor(c["joint_vel"]),
                    ],
                    -1,
                )
            )
    task.clip = torch.stack(clips).float()
    task.hold_ref = task.clip[1, 0]
    task.family = torch.as_tensor(family).long()
    task.row = torch.arange(len(family))
    task.hold = torch.zeros(len(family))
    task.q_dq = torch.as_tensor(q).float()
    task.q_ddq = torch.as_tensor(dq).float()
    ticks = np.arange(-13, 14)

    def sample():
        samples = []
        for k in ticks:
            task.k = torch.full((len(family),), int(STRIKE_FRAME + k))
            samples.append(task._reference()[0].numpy())
        return np.stack(samples, axis=1)

    return ticks * task.dt, task, sample


def eligible_rows(bank, adapter, cfg):
    f = adapter["family"].astype(int)
    y = bank["target_position_offset"][:, 1]
    right, split, left = cfg.side_bounds
    lead = np.ceil(np.minimum(bank["time_to_strike"], 1.2 - 1e-5) / 0.02) * 0.02
    ok = (f >= 0) & (f < 4) & adapter["qualified"].astype(bool)
    ok &= lead + 1e-6 >= np.asarray(cfg.minimum_lead)[f.clip(0, 3)]
    ok &= np.choose(
        f.clip(0, 3), [(y >= right) & (y <= split), (y >= split) & (y <= left), y <= right, y >= left]
    )
    return np.flatnonzero(ok)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--assets", type=Path, default=ASSETS)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--per-family", type=int)
    p.add_argument("--seed", type=int, default=712)
    p.add_argument("--peak", type=float, default=1.0)
    p.add_argument("--objective", choices=["landing", "kinematic"], default="landing")
    p.add_argument("--drift-m", type=float, default=0.10)
    p.add_argument("--aim-m", type=float, default=0.30)
    p.add_argument("--mesh-drift-calibration", type=Path)
    p.add_argument("--recovery-weight", type=float, default=0.0)
    args = p.parse_args()
    if not np.isfinite(args.recovery_weight) or args.recovery_weight < 0:
        p.error("recovery weight must be finite and nonnegative")
    bias = load_drift_calibration(args.mesh_drift_calibration) if args.mesh_drift_calibration else None
    if not (
        np.isfinite([args.peak, args.drift_m, args.aim_m]).all()
        and args.peak >= 0
        and min(args.drift_m, args.aim_m) > 0
    ):
        p.error("cost scales must be positive and peak weight nonnegative")
    cfg = TaskCfg()
    bankpath = args.assets / "physical_tuple_bank.npz"
    adpath = args.assets / "reference_adapter.npz"
    with np.load(bankpath) as bank, np.load(adpath) as ad:
        ids = eligible_rows(bank, ad, cfg)
        fam, pos, vel = ad["family"], bank["target_position_offset"], bank["target_velocity"]
        vin, spin, aims = bank["incoming_velocity"], bank["incoming_spin"], bank["intended_landing_xy"]
        aq, av = ad["delta_q"], ad["delta_dq"]
    if args.per_family:
        rng = np.random.default_rng(args.seed)
        ids = np.sort(
            np.concatenate([rng.choice(ids[fam[ids] == f], args.per_family, replace=False) for f in range(4)])
        )
    solver = WindowIK(cost=Cost(peak=args.peak, recovery=args.recovery_weight))
    coeff = []
    for start in range(0, len(ids), 256):
        chunk = ids[start : start + 256]
        t, task, sample = clip_states(args.assets, fam[chunk], aq[chunk], av[chunk])
        task._fit_window = True
        for i, s in zip(chunk, sample()):
            n = vel[i] / np.linalg.norm(vel[i])
            coeff.append(
                solver.solve(
                    t,
                    s[:, :7],
                    s[:, 13:44],
                    pos[i],
                    vel[i],
                    n,
                    1 if fam[i] % 2 == 0 else -1,
                    ball=(
                        BallWindow.from_command(
                            pos[i], vel[i], n, vin[i], spin[i], aims[i], args.drift_m, args.aim_m,
                            mesh_bias=None if bias is None else bias[fam[i]],
                        )
                        if args.objective == "landing"
                        else None
                    ),
                )
            )
    np.savez_compressed(
        args.out,
        ids=ids,
        coeff=np.asarray(coeff, "f"),
        minimum_lead=cfg.minimum_lead,
        complete_lead=cfg.complete_lead,
        bank_hash=hashlib.sha256(bankpath.read_bytes()).hexdigest(),
        adapter_hash=hashlib.sha256(adpath.read_bytes()).hexdigest(),
        objective=args.objective,
        arrival_offsets_s=np.asarray(ARRIVAL_OFFSETS) if args.objective == "landing" else np.empty(0),
        peak=args.peak,
        recovery_weight=args.recovery_weight,
        mesh_calibration_sha256=hashlib.sha256(args.mesh_drift_calibration.read_bytes()).hexdigest() if bias is not None else "",
        drift_m=args.drift_m,
        aim_m=args.aim_m,
        seed=args.seed,
    )


if __name__ == "__main__":
    main()
