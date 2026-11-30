"""C2 joint correction around contact. Works with numpy arrays and torch tensors."""

import json

CENTERS = (-0.12, -0.06, 0.0, 0.06, 0.12)
WIDTH = 0.06
STROKE_JOINTS = (2, 5, 8, 13, 18, 22, 24, 26, 28, 30)


def basis(t, centers, maximum):
    """Cardinal cubic B-spline basis and its first two time derivatives."""
    x = (t[..., None] - centers) / WIDTH
    u = abs(x)
    a = maximum(1 - u, 0.0)
    b = maximum(2 - u, 0.0)
    sign = (x > 0) * 1.0 - (x < 0) * 1.0
    value = (b**3 - 4 * a**3) / 6
    rate = -(b * b - 4 * a * a) * sign / (2 * WIDTH)
    acceleration = (b - 4 * a) / WIDTH**2
    return value, rate, acceleration


def direct_clock(cfg):
    """All parameters that affect the direct teacher pose as a function of time."""
    keys = (
        "extra_recovery_s",
        "extra_step_lead_s",
        "extra_front_load",
        "extra_front_margin",
        "extra_urgent_load",
        "extra_urgent_notice",
        "extra_cruise_s",
        "extra_cruise_step",
        "extra_cruise_brake",
        "extra_cruise_taper",
        "minimum_lead",
        "complete_lead",
    )
    return json.dumps({key: getattr(cfg, key) for key in keys}, sort_keys=True)


def projected_range_excess(q, qd, lo, hi, lookahead, margin, positive):
    """Signed intrusion into a joint's reserve at q + lookahead * qd, in radians."""
    ahead = q + lookahead * qd
    return positive(ahead - (hi - margin), 0.0) - positive((lo + margin) - ahead, 0.0)
