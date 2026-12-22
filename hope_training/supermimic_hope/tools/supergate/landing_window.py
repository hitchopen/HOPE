"""Local first-contact and landing model for timing-sensitive teacher fitting."""

from dataclasses import dataclass
import numpy as np
import torch
from supermimic_hope.core.landing_timing import (
    ARRIVAL_OFFSETS,
    contact_landings,
    landing_residual,
    launch_landing,
)


def landing(point, vin, spin, racket_velocity, normal):
    """Use the training task's paddle impulse, outgoing spin and flight integrator."""
    shape = point.shape

    def tensor(x):
        return torch.as_tensor(np.broadcast_to(x, shape).copy().reshape(-1, 3), dtype=torch.float64)

    return (
        launch_landing(*(tensor(x) for x in (point, vin, spin, racket_velocity, normal)))
        .numpy()
        .reshape(*shape[:-1], 2)
    )


@dataclass
class BallWindow:
    center: np.ndarray
    incoming: np.ndarray
    spin: np.ndarray
    aim: np.ndarray
    offsets: tuple = ARRIVAL_OFFSETS
    drift_m: float = 0.10
    aim_m: float = 0.30
    radius: float = 0.02
    blade_radius: float = 0.085
    mesh_bias: np.ndarray | None = None  # calibrated horizontal drift per delay

    def __post_init__(self):
        if (
            len(self.offsets) < 2
            or self.offsets.count(0.0) != 1
            or len(set(self.offsets)) != len(self.offsets)
            or not np.isfinite(self.offsets).all()
        ):
            raise ValueError("arrival offsets must be finite and distinct and include a nominal strike")
        if not all(np.isfinite(v) and v > 0 for v in (self.drift_m, self.aim_m)):
            raise ValueError("landing cost scales must be finite and positive")

    @classmethod
    def from_command(cls, point, velocity, normal, incoming, spin, aim=None, drift_m=0.10, aim_m=0.30, mesh_bias=None):
        point, velocity, normal, incoming, spin = map(np.asarray, (point, velocity, normal, incoming, spin))
        if aim is None:
            aim = landing(point[None], incoming, spin, velocity, normal)[0]
        return cls(point, incoming, spin, np.asarray(aim), drift_m=drift_m, aim_m=aim_m, mesh_bias=mesh_bias)

    def _contacts(self, t, p, n):
        def tensor(x):
            return torch.as_tensor(np.array(x, copy=True), dtype=torch.float64)

        xy, radial, gap, hit = contact_landings(
            tensor(t),
            tensor(p),
            tensor(n),
            tensor(self.center)[None],
            tensor(self.incoming)[None],
            tensor(self.spin)[None],
            tensor(self.offsets),
            self.radius,
            self.blade_radius,
        )

        if self.mesh_bias is not None:
            if self.offsets != ARRIVAL_OFFSETS:
                raise ValueError("calibrated IK requires the fitted arrival offsets")
            xy = xy + tensor(self.mesh_bias)
        return xy, radial, gap, hit

    def evaluate(self, t, p, n):
        return tuple(x.numpy() for x in self._contacts(t, p, n))

    def residual(self, t, p, n):
        xy, radial, gap, _ = self._contacts(t, p, n)
        aim = torch.as_tensor(self.aim, dtype=xy.dtype)
        return landing_residual(
            xy,
            radial,
            gap,
            aim,
            self.offsets.index(0.0),
            self.drift_m,
            self.aim_m,
            self.blade_radius,
            shifts=torch.as_tensor(self.offsets, dtype=xy.dtype),
        ).numpy()

    def linearize(self, t, p, n, jp, jn):
        eps = 1e-4
        pos = np.concatenate((p[None], p[None] + eps * jp.transpose(2, 0, 1)))
        normal = np.concatenate((n[None], n[None] + eps * jn.transpose(2, 0, 1)))
        result = self.residual(t, pos, normal)
        return result[0], ((result[1:] - result[0]) / eps).T
