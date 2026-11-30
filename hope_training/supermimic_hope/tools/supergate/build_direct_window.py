"""Fit the moving contact window on the direct-bank teacher at specified notice ticks."""

import argparse, hashlib, sys
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import torch

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from build_questions import ASSETS, Racket
from window_ik import Cost, WindowIK
from landing_window import BallWindow
from supermimic_hope.core.landing_timing import ARRIVAL_OFFSETS, load_drift_calibration
from supermimic_hope.core.task import TaskCfg, FourStrokeTask, STRIKE_FRAME, LAST_FRAME
from supermimic_hope.core.stroke_window import CENTERS, STROKE_JOINTS, basis, direct_clock


def task_for(bank, assets, N, model, overlay=""):
    cfg = TaskCfg(
        assets=str(assets.resolve()),
        extra_bank=str(bank.resolve()),
        extra_probability=1.0,
        direct_window_adapter=str(overlay),
    )
    sim = SimpleNamespace(cfg=SimpleNamespace(pd_scale=(1.0, 1.0)), N=N, model=model, device="cpu")
    return FourStrokeTask(sim, cfg)


def sample(task, compact, ticks, notice_tick):
    task.row = task.extra[torch.as_tensor(compact)]
    task.family = task.q_family[task.row]
    task.direct.fill_(True)
    task.notice.fill_(notice_tick * task.dt)
    task.hold.zero_()
    states = []
    for k in ticks:
        task.k.fill_(STRIKE_FRAME + int(k))
        states.append(task._reference()[0].numpy())
    return np.stack(states, axis=1)


def contact_errors(fk, states, task, ticks):
    """Per-row worst normalized error from positions and from supplied velocity labels."""
    sign = torch.where(task.family % 2 == 0, 1.0, -1.0)
    pose, face, rate = zip(*(fk(torch.as_tensor(frame), sign) for frame in states.transpose(1, 0, 2)))
    pose, face, rate = (torch.stack(a, 1).numpy() for a in (pose, face, rate))
    velocity = task.q_vel[task.row].numpy()
    target = task.q_pos[task.row].numpy()[:, None] + ticks[None, :, None] * task.dt * velocity[:, None]
    direction = velocity / np.linalg.norm(velocity, axis=1, keepdims=True)
    pos = np.linalg.norm(pose - target, axis=-1) / 0.03
    angle = np.rad2deg(np.arccos((face * direction[:, None]).sum(-1).clip(-1, 1))) / 10.0
    actual = np.gradient(pose, task.dt, axis=1, edge_order=2)
    return np.stack(
        [
            np.maximum.reduce([pos, angle, np.linalg.norm(v - velocity[:, None], axis=-1) / 0.30])
            for v in (actual, rate)
        ],
        axis=-1,
    )


def landing_scores(task, fk, ticks, states, balls):
    sign = torch.where(task.family % 2 == 0, 1.0, -1.0)
    p, n, _ = zip(*(fk(torch.as_tensor(frame), sign) for frame in states.transpose(1, 0, 2)))
    p, n = torch.stack(p, 1).numpy(), torch.stack(n, 1).numpy()
    return np.array(
        [np.sum(ball.residual(ticks * task.dt, pp[None], nn[None]) ** 2) for ball, pp, nn in zip(balls, p, n)]
    )


def choose_correction(task, fk, ticks, source, smooth, coeff, balls=None):
    # Protect a center that the original teacher already satisfies under either
    # velocity convention. Keep every input row, including fallbacks.
    center = int(np.flatnonzero(ticks == 0)[0])
    baseline = contact_errors(fk, source, task, ticks)

    def score(errors):
        return errors[:, abs(ticks) <= 2].max(axis=(1, 2))

    best = score(baseline) if balls is None else landing_scores(task, fk, ticks, source, balls)
    limit = np.maximum(1.0, baseline[:, center])
    amplitude = np.zeros(len(source))
    accepted = np.zeros(len(source), bool)
    B, Bd, _ = basis(ticks * task.dt, np.array(CENTERS), np.maximum)
    cols = np.array(STROKE_JOINTS)
    for alpha in (1.0, 0.5, 0.25):
        trial = smooth.copy()
        trial[:, :, 13 + cols] += alpha * (B @ coeff)
        trial[:, :, 44 + cols] += alpha * (Bd @ coeff)
        err = contact_errors(fk, trial, task, ticks)
        cost = score(err) if balls is None else landing_scores(task, fk, ticks, trial, balls)
        keep = (err[:, center] <= limit + 1e-5).all(axis=1) & (cost < best - 1e-5)
        best = np.where(keep, cost, best)
        amplitude = np.where(keep, alpha, amplitude)
        accepted |= keep
    return coeff * amplitude[:, None, None], accepted


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("bank", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--assets", type=Path, default=ASSETS)
    p.add_argument("--notices", nargs="+", type=float, default=[0.3, 0.4])
    p.add_argument("--per-family", type=int)
    p.add_argument("--drift-m", type=float, default=0.10)
    p.add_argument("--aim-m", type=float, default=0.30)
    p.add_argument("--seed", type=int, default=811)
    p.add_argument("--objective", choices=["landing", "kinematic"], default="landing")
    p.add_argument(
        "--aim-xy",
        type=float,
        nargs=2,
        help="landing aim in station coordinates; default is the commissioned shot",
    )
    p.add_argument("--mesh-drift-calibration", type=Path)
    p.add_argument("--recovery-weight", type=float, default=0.0)
    args = p.parse_args()
    if not np.isfinite(args.recovery_weight) or args.recovery_weight < 0:
        p.error("recovery weight must be finite and nonnegative")
    bias = load_drift_calibration(args.mesh_drift_calibration) if args.mesh_drift_calibration else None
    if not all(np.isfinite(v) and v > 0 for v in (args.drift_m, args.aim_m)):
        p.error("landing cost scales must be finite and positive")
    if args.aim_xy and not np.isfinite(args.aim_xy).all():
        p.error("--aim-xy must contain finite coordinates")
    ticks = np.unique(np.round(np.asarray(args.notices) / 0.02).astype(int))
    if (
        len(ticks) != len(args.notices)
        or min(ticks) < 12
        or max(ticks) > LAST_FRAME
        or not np.allclose(np.sort(args.notices), ticks * 0.02)
    ):
        p.error("notices must be distinct control ticks from 0.24 seconds")
    z = np.load(args.bank)
    aims = z["intended_landing_xy"] if "intended_landing_xy" in z else None
    rows = np.flatnonzero(z["qualified"])
    fam = z["family"][rows]
    if args.per_family:
        rng = np.random.default_rng(args.seed)
        selected = np.sort(
            np.concatenate(
                [rng.choice(np.flatnonzero(fam == f), args.per_family, replace=False) for f in np.unique(fam)]
            )
        )
    else:
        selected = np.arange(len(rows))
    if not len(selected):
        p.error("empty question pool")
    t = np.arange(-14, 15)
    ik = WindowIK(cost=Cost(recovery=args.recovery_weight))
    out = np.empty((len(selected), len(ticks), 5, 10), "f")
    accepted = np.zeros(out.shape[:2], dtype=bool)
    racket = Racket()
    batch_size = min(256, len(selected))
    task = task_for(args.bank, args.assets, batch_size, ik.m)
    task._fit_direct_window = True
    for start in range(0, len(selected), batch_size):
        seg = selected[start : start + batch_size]
        padded = np.pad(seg, (0, batch_size - len(seg)), mode="edge")
        for j, notice in enumerate(ticks):
            task._fit_direct_window = False
            original = sample(task, padded, t, notice)
            task._fit_direct_window = True
            states = sample(task, padded, t, notice)
            balls = []
            for i, q in enumerate(states[: len(seg)]):
                row = task.row[i]
                v = task.q_vel[row].numpy()
                ball = None
                if args.objective == "landing":
                    ball = BallWindow.from_command(
                        task.q_pos[row].numpy(),
                        v,
                        v / np.linalg.norm(v),
                        task.q_vin[row].numpy(),
                        task.q_spin[row].numpy(),
                        args.aim_xy if args.aim_xy is not None or aims is None else aims[rows[seg[i]]],
                        args.drift_m,
                        args.aim_m,
                        mesh_bias=None if bias is None else bias[int(task.family[i])],
                    )
                    balls.append(ball)
                out[start + i, j] = ik.solve(
                    t * 0.02,
                    q[:, :7],
                    q[:, 13:44],
                    task.q_pos[row].numpy(),
                    v,
                    v / np.linalg.norm(v),
                    1 if int(task.family[i]) % 2 == 0 else -1,
                    labelled_rates=np.c_[q[:, 7:13], q[:, 44:]],
                    ball=ball,
                )
            coeff = np.pad(
                out[start : start + len(seg), j], ((0, len(padded) - len(seg)), (0, 0), (0, 0)), mode="edge"
            )
            correction, keep = choose_correction(
                task,
                racket,
                t,
                original,
                states,
                coeff,
                (balls + [balls[-1]] * (len(padded) - len(balls))) if balls else None,
            )
            out[start : start + len(seg), j] = correction[: len(seg)]
            accepted[start : start + len(seg), j] = keep[: len(seg)]
    np.savez_compressed(
        args.out,
        ids=rows[selected],
        ticks=ticks,
        coeff=out,
        accepted=accepted,
        objective=args.objective,
        arrival_offsets_s=np.asarray(ARRIVAL_OFFSETS) if args.objective == "landing" else np.empty(0),
        recovery_weight=args.recovery_weight,
        mesh_calibration_sha256=hashlib.sha256(args.mesh_drift_calibration.read_bytes()).hexdigest() if bias is not None else "",
        drift_m=args.drift_m,
        aim_m=args.aim_m,
        aim_xy=np.asarray(args.aim_xy if args.aim_xy is not None else [], dtype=float),
        clock=direct_clock(task.cfg),
        bank_hashes=[hashlib.sha256(args.bank.read_bytes()).hexdigest()],
        seed=args.seed,
    )


if __name__ == "__main__":
    main()
