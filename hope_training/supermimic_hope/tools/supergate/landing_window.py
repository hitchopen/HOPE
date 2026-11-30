"""Local first-contact and landing model for timing-sensitive teacher fitting."""

from dataclasses import dataclass
import numpy as np
import torch
from supermimic_hope.core.task import paddle_contact, flight_landing


def landing(point, vin, spin, racket_velocity, normal):
    """Use the training task's paddle impulse, outgoing spin and flight integrator."""
    shape = point.shape

    def tensor(x):
        return torch.as_tensor(np.broadcast_to(x, shape).copy().reshape(-1, 3), dtype=torch.float64)

    vo, wo = paddle_contact(
        tensor(vin), tensor(racket_velocity), tensor(normal), tensor(spin), with_spin=True
    )
    return flight_landing(tensor(point), vo, wo).numpy().reshape(*shape[:-1], 2)


@dataclass
class BallWindow:
    center: np.ndarray
    incoming: np.ndarray
    spin: np.ndarray
    aim: np.ndarray
    offsets: tuple = (-0.02, 0.0, 0.02)
    drift_m: float = 0.10
    aim_m: float = 0.30
    radius: float = 0.02
    blade_radius: float = 0.085

    @classmethod
    def from_command(cls, point, velocity, normal, incoming, spin, aim=None, drift_m=0.10, aim_m=0.30):
        point, velocity, normal, incoming, spin = map(np.asarray, (point, velocity, normal, incoming, spin))
        if aim is None:
            aim = landing(point[None], incoming, spin, velocity, normal)[0]
        return cls(point, incoming, spin, np.asarray(aim), drift_m=drift_m, aim_m=aim_m)

    def evaluate(self, t, p, n):
        """p,n are independent strokes (batch,time,3). Intersect each delayed
        flight with its moving signed playing surface; retain the first crossing.
        An edge miss retains a differentiable radial error for the optimizer."""
        n = n / np.maximum(np.linalg.norm(n, axis=-1, keepdims=True), 1e-9)
        shifts = np.asarray(self.offsets)
        u = t[None, :] - shifts[:, None]
        a = (
            np.array([0.0, 0.0, -9.81])
            - 0.12453915600992894 * np.linalg.norm(self.incoming) * self.incoming
            + 0.00379260504480258 * np.cross(self.spin, self.incoming)
        )
        b = self.center + u[..., None] * self.incoming + 0.5 * (u * u)[..., None] * a
        dist = ((b[None] - p[:, None]) * n[:, None]).sum(-1) - self.radius
        down = (dist[:, :, :-1] >= 0) & (dist[:, :, 1:] < 0)
        crossed = down.any(-1)
        k = np.where(crossed, down.argmax(-1), np.argmin(abs(dist[:, :, :-1]), axis=-1))
        batch = np.arange(len(p))[:, None]
        delay = np.arange(len(shifts))[None, :]
        d0 = dist[batch, delay, k]
        d1 = dist[batch, delay, k + 1]
        frac = np.clip(d0 / np.where(abs(d0 - d1) > 1e-8, d0 - d1, 1.0), 0, 1)
        tt = t[k] + frac * (t[k + 1] - t[k])

        def interp(v):
            return v[batch, k] * (1 - frac[..., None]) + v[batch, k + 1] * frac[..., None]

        nn = interp(n)
        nn /= np.maximum(np.linalg.norm(nn, axis=-1, keepdims=True), 1e-9)
        age = tt - shifts
        ball = self.center + age[..., None] * self.incoming + 0.5 * age[..., None] ** 2 * a
        rel = ball - interp(p)
        tangent = rel - nn * (rel * nn).sum(-1, keepdims=True)
        radial = np.linalg.norm(tangent, axis=-1)
        speed = interp(np.gradient(p, t, axis=1, edge_order=2))
        # Turning of the face changes the velocity at an off-centre contact.
        omega = np.cross(nn, interp(np.gradient(n, t, axis=1, edge_order=2)))
        surface = speed + np.cross(omega, tangent)
        xy = landing(ball, self.incoming + age[..., None] * a, self.spin, surface, nn)
        plane_error = np.where(crossed, 0.0, (1 - frac) * d0 + frac * d1)
        return xy, radial, plane_error, crossed & (radial <= self.blade_radius)

    def residual(self, t, p, n):
        xy, radial, gap, _ = self.evaluate(t, p, n)
        middle = self.offsets.index(0.0)
        other = [i for i in range(len(self.offsets)) if i != middle]
        drift = (xy[:, other] - xy[:, middle, None]) / self.drift_m
        # The nominal goal prevents a stroke with three identical but poor returns.
        target = (xy[:, middle] - self.aim) / self.aim_m
        edge = np.maximum(0, radial - (self.blade_radius - 0.012)) / 0.015
        return np.concatenate(
            (
                drift.reshape(len(xy), -1) / np.sqrt(len(other)),
                target,
                edge / np.sqrt(len(self.offsets)),
                gap / 0.015,
            ),
            axis=1,
        )

    def linearize(self, t, p, n, jp, jn):
        eps = 1e-4
        pos = np.concatenate((p[None], p[None] + eps * jp.transpose(2, 0, 1)))
        normal = np.concatenate((n[None], n[None] + eps * jn.transpose(2, 0, 1)))
        result = self.residual(t, pos, normal)
        return result[0], ((result[1:] - result[0]) / eps).T
