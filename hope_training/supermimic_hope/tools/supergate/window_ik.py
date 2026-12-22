"""Offline ten-axis trajectory IK around an existing teacher or recorded stroke."""

from dataclasses import dataclass
import numpy as np
import mujoco
from supermimic_hope import a3
from supermimic_hope.core.stroke_window import CENTERS, STROKE_JOINTS, STROKE_SPEED, basis, projected_range_excess, recovery_phase


@dataclass(frozen=True)
class Cost:
    position_m: float = 0.03
    velocity_mps: float = 0.30
    face_chord: float = 2 * np.sin(np.deg2rad(10) / 2)
    window_s: float = 0.04
    pose: float = 0.18
    speed: float = 0.08
    effort: float = 0.18
    peak: float = 1.0
    jerk: float = 0.015
    recovery: float = 0.0


class WindowIK:
    """Gauss-Newton with backtracking on the nonlinear objective. Effort uses
    the articulated inertia at each original pose and the original bias force.
    The floating base and non-stroke joints follow the input trajectory.
    Inputs use the A3 policy joint order, metres, radians and seconds."""

    def __init__(self, model=None, cost=Cost()):
        self.m = model if model is not None else a3.build_model()[0]
        self.d = mujoco.MjData(self.m)
        self.ix = a3.indices(self.m)
        self.cols = np.array(STROKE_JOINTS)
        self.dof = self.ix["dof"][self.cols]
        self.site = self.ix["racket_site"]
        self.effort = np.array([self.m.actuator(a3.JOINTS[j] + "_pd").forcerange[1] for j in self.cols])
        self.speed = np.array(STROKE_SPEED)
        self.excursion = 0.5 * (a3.QDES_HI - a3.QDES_LO)[self.cols]
        self.hard_lo, self.hard_hi = self.m.jnt_range[self.m.dof_jntid[self.dof]].T
        self.cfg = cost

    def solve(
        self,
        t,
        root,
        q0,
        point,
        velocity,
        normal,
        side,
        *,
        face_offset=0.0,
        prior=None,
        iterations=8,
        ball=None,
        labelled_rates=None
    ):
        t, root, q0 = map(np.asarray, (t, root, q0))
        dt = np.diff(t)
        if len(t) < 7 or min(dt) <= 0 or np.max(dt) > 1.03 * np.min(dt):
            raise ValueError("window IK requires regularly sampled trajectory")
        h = np.mean(dt)
        cfg = self.cfg
        B, Bd, Bdd = basis(t, np.asarray(CENTERS), np.maximum)
        I = np.eye(len(self.cols))

        def lift(b):
            return np.einsum("ik,ac->iakc", b, I).reshape(len(t), len(I), -1)

        Q, V, A = map(lift, (B, Bd, Bdd))
        nvar = Q.shape[-1]
        D = lambda x: np.gradient(x, h, axis=0, edge_order=2)
        qd0 = D(q0)
        # Differentiate the floating-base pose in MuJoCo tangent coordinates.
        fullq = np.tile(self.m.qpos0, (len(t), 1))
        fullq[:, :7] = root
        fullq[:, self.ix["qpos"]] = q0
        v0 = np.zeros((len(t), self.m.nv))
        for i in range(len(t)):
            l, r = max(0, i - 1), min(len(t) - 1, i + 1)
            mujoco.mj_differentiatePos(self.m, v0[i], (r - l) * h, fullq[l], fullq[r])
        acc = D(v0)
        M = np.empty((len(t), len(I), len(I)))
        tau = np.empty((len(t), len(I)))
        for i in range(len(t)):
            self.d.qpos[:] = fullq[i]
            self.d.qvel[:] = v0[i]
            mujoco.mj_fwdPosition(self.m, self.d)
            mujoco.mj_fwdVelocity(self.m, self.d)
            inertia = np.empty(self.m.nv)
            mujoco.mj_mulM(self.m, self.d, inertia, acc[i])
            tau[i] = (inertia + self.d.qfrc_bias)[self.dof] / self.effort
            for k, j in enumerate(self.dof):
                unit = np.zeros(self.m.nv)
                unit[j] = 1
                mujoco.mj_mulM(self.m, self.d, inertia, unit)
                M[i, :, k] = inertia[self.dof] / self.effort
        tauJ = M @ A
        jw = np.flatnonzero(abs(t) <= cfg.window_s + 1e-5)
        if len(jw) < 3:
            raise ValueError("contact window missing")
        # Use one neighbour on each side for the physical velocity at the edges.
        wi = np.arange(jw[0] - 1, jw[-1] + 2)
        if wi[0] < 0 or wi[-1] >= len(t):
            raise ValueError("contact window lacks surrounding frames")
        lo = a3.QDES_LO[self.cols]
        hi = a3.QDES_HI[self.cols]
        ref = q0[:, self.cols] if prior is None else np.asarray(prior)
        # Preserve any pre-existing excursion in an input recording. An update
        # must stay within the admissible interval at every sampled teacher tick.
        lower = np.minimum(lo, q0[:, self.cols])
        upper = np.maximum(hi, q0[:, self.cols])

        def evaluate(x, linearize=True):
            q = q0.copy()
            q[:, self.cols] += Q @ x
            p, n, JP, JN = [], [], [], []
            labelled_velocity = []
            for i in wi:
                self.d.qpos[:] = fullq[i]
                self.d.qpos[self.ix["qpos"]] = q[i]
                mujoco.mj_kinematics(self.m, self.d)
                mujoco.mj_comPos(self.m, self.d)
                axis = self.d.site_xmat[self.site].reshape(3, 3)[:, 1].copy()
                pos = self.d.site_xpos[self.site] + axis * face_offset
                jp = np.zeros((3, self.m.nv))
                jr = np.zeros_like(jp)
                mujoco.mj_jac(self.m, self.d, jp, jr, pos, self.m.site_bodyid[self.site])
                p.append(pos)
                n.append(side * axis)
                JP.append(jp[:, self.dof] @ Q[i])
                if labelled_rates is not None:
                    rate = np.zeros(self.m.nv)
                    rate[:6] = labelled_rates[i, :6]
                    rate[self.ix["dof"]] = labelled_rates[i, 6:]
                    rate[self.dof] += V[i] @ x
                    labelled_velocity.append(jp @ rate)
                JN.append(np.cross(jr[:, self.dof].T, side * axis).T @ Q[i])
            p, n, JP, JN = map(np.array, (p, n, JP, JN))
            res = []
            jac = []

            def add(r, j, w=1.0):
                s = (w / len(r)) ** 0.5
                res.append((r * s).ravel())
                if linearize:
                    jac.append((j * s).reshape(-1, nvar))

            if ball is not None:
                if linearize:
                    br, bj = ball.linearize(t[wi], p, n, JP, JN)
                    add(br[None], bj[None])
                else:
                    res.append(ball.residual(t[wi], p[None], n[None])[0])
                k = int(np.argmin(abs(t[wi])))
                # Anchor only the commissioned instant. The side times have their
                # own geometry, face and speed and are judged on the resulting XY.
                add((p[k : k + 1] - point) / cfg.position_m, JP[k : k + 1] / cfg.position_m, 0.25)
                add((n[k : k + 1] - normal) / cfg.face_chord, JN[k : k + 1] / cfg.face_chord, 0.15)
                add(
                    (D(p)[k : k + 1] - velocity) / cfg.velocity_mps, D(JP)[k : k + 1] / cfg.velocity_mps, 0.12
                )
            else:
                add((p[1:-1] - point - t[jw, None] * velocity) / cfg.position_m, JP[1:-1] / cfg.position_m)
                add((D(p)[1:-1] - velocity) / cfg.velocity_mps, D(JP)[1:-1] / cfg.velocity_mps)
                add((n[1:-1] - normal) / cfg.face_chord, JN[1:-1] / cfg.face_chord)
                if labelled_rates is not None:
                    # The simulator consumes the supplied velocities as well as the positions.
                    # Price both conventions, with a separate residual on the intended instant.
                    label = (np.asarray(labelled_velocity)[1:-1] - velocity) / cfg.velocity_mps
                    dv = D(JP)[1:-1] / cfg.velocity_mps
                    add(label, dv)
                    k = np.argmin(abs(t[jw]))
                    add(label[k : k + 1], dv[k : k + 1], 3.0)
                    add(
                        (p[k + 1 : k + 2] - point - t[jw[k]] * velocity) / cfg.position_m,
                        JP[k + 1 : k + 2] / cfg.position_m,
                        2.0,
                    )
                    add((n[k + 1 : k + 2] - normal) / cfg.face_chord, JN[k + 1 : k + 2] / cfg.face_chord, 2.0)
            add((q[:, self.cols] - ref) / self.excursion, Q / self.excursion[:, None], cfg.pose)
            rate = qd0[:, self.cols] + V @ x
            if ball is not None:
                # Preserve one 50 Hz control tick of travel before the hard stop.
                reserve = projected_range_excess(
                    q[:, self.cols], rate, self.hard_lo, self.hard_hi, 0.02, 0.02, np.maximum
                )
                add(reserve / 0.02, (Q + 0.02 * V) * (reserve != 0)[:, :, None] / 0.02)
            v = rate / self.speed
            vJ = V / self.speed[:, None]
            if cfg.recovery:
                # Same elapsed-time envelope, speed budgets and waist return as the learner.
                phase = recovery_phase(t)[:, None]
                weight = np.sqrt(phase)
                excess = np.maximum(abs(v) - (1.0 - 0.85 * phase), 0.0)
                home = (q[:, self.cols[1:3]] + 0.08 * rate[:, 1:3] - a3.DEFAULT_Q[self.cols[1:3]]) / 0.12
                home_excess = np.maximum(abs(home) - 0.04 / 0.12, 0.0)
                for value, direction, J in (
                    (excess, np.sign(v), vJ),
                    (home_excess, np.sign(home), (Q[:, 1:3] + 0.08 * V[:, 1:3]) / 0.12),
                ):
                    # Squared residual equals the pseudo-Huber cost without cancellation near zero.
                    root = np.sqrt(1.0 + value**2)
                    residual = value / np.sqrt(root + 1.0)
                    deriv = np.sqrt(root + 1.0) / (2.0 * root)
                    add(weight * residual, (weight * deriv * direction * (value > 0))[:, :, None] * J,
                        cfg.recovery / value.shape[1])
            add(v, vJ, cfg.speed)
            u = tau + tauJ @ x
            add(u, tauJ, cfg.effort)
            add(u * abs(u), 2 * abs(u)[:, :, None] * tauJ, cfg.peak)
            # Give the most heavily loaded axis its own cost during each tick.
            hot = np.argmax(abs(u), axis=1)
            row = np.arange(len(t))
            peak = u[row, hot, None]
            add(peak * abs(peak), 2 * abs(peak)[:, :, None] * tauJ[row, hot, None, :], 4 * cfg.peak)
            add(v * abs(v), 2 * abs(v)[:, :, None] * vJ, cfg.peak)
            # Change in normalized effort per 20 ms control tick.
            add(0.02 * D(u), 0.02 * D(tauJ), cfg.jerk)
            limits = q[:, self.cols]
            excess = np.minimum(limits - lo, 0) + np.maximum(limits - hi, 0)
            add(excess / 0.01, Q * ((limits < lo) | (limits > hi))[:, :, None])
            return np.concatenate(res), np.vstack(jac) if linearize else None

        x = np.zeros(nvar)
        for _ in range(iterations):
            r, j = evaluate(x)
            dx = np.linalg.solve(j.T @ j + 0.01 * np.eye(nvar), -j.T @ r)
            if np.max(abs(dx)) < 1e-5:
                break
            for step in (1.0, 0.5, 0.25, 0.125, 0.0625):
                trial = x + step * dx
                # A single scale per joint preserves the C2 correction and projects
                # all knots into the position box without clipping the rate labels.
                delta = Q @ trial
                clearance = np.where(delta > 0, upper - q0[:, self.cols], q0[:, self.cols] - lower)
                fraction = np.min(
                    np.where(abs(delta) > 1e-12, clearance / np.maximum(abs(delta), 1e-12), 1.0), axis=0
                )
                trial = (trial.reshape(len(CENTERS), -1) * fraction.clip(0, 1)).ravel()
                rr, _ = evaluate(trial, linearize=False)
                if rr @ rr < r @ r:
                    x = trial
                    break
            else:
                break
        return x.reshape(len(CENTERS), len(I))
