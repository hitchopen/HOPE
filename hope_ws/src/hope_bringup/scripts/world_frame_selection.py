"""Operator-selectable layouts of the venue mocap world.

Everything downstream consumes one canonical table frame, ``table_p1_to_p2_v1``:
origin at our robot's near-left table-surface corner, +X toward the opponent,
+Y left, +Z up, table over ``x=[0,L]``, ``y=[-W,0]``. The lifecycle
``world_frame`` selection only names how the Z-up mocap stream is laid out, and
maps it into that frame with one proper yaw and translation:

    canonical = Rz(yaw) * source + translation

``hope`` is the venue transform already recorded for this setup: the Motive
``motive_to_world`` entry of hope_world_frame.yaml, or the operator-confirmed
canonical VRPN world. Nothing is added to it here.

``center_*`` describes a stream whose origin is the table-surface centre (the
HITTER convention). The suffix names the side of that origin, along a stream
axis, on which OUR robot stands; it fixes the yaw that turns the stream so our
robot ends up at canonical ``x < 0``. The opponent then stands at ``x > L``.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
from typing import Mapping, Sequence


WORLD_FRAME_HOPE = "hope"
# Stream axis pointing from the table centre toward our robot -> quarter turns of +Z yaw.
_CENTER_QUARTER_TURNS = {
    "center_xneg": 0,
    "center_ypos": 1,
    "center_xpos": 2,
    "center_yneg": 3,
}
WORLD_FRAMES = (WORLD_FRAME_HOPE, *_CENTER_QUARTER_TURNS)
_HALF = math.sqrt(0.5)
# (cos, sin) of the yaw and of half the yaw, exact for quarter turns.
_YAW = ((1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0))
_HALF_YAW = ((1.0, 0.0), (_HALF, _HALF), (0.0, 1.0), (_HALF, -_HALF))


def normalize_world_frame(value: object) -> str:
    frame = str(value).strip()
    if frame not in WORLD_FRAMES:
        raise ValueError("world_frame must be one of " + ", ".join(WORLD_FRAMES))
    return frame


def selected_world_frame(environ: Mapping[str, str] = os.environ) -> str:
    """The lifecycle selection the managed Laptop runtime exports to its receiver."""
    return normalize_world_frame(environ.get("HOPE_LIFECYCLE_WORLD_FRAME", WORLD_FRAME_HOPE))


def _dimensions(length_m: object, width_m: object) -> tuple[float, float]:
    length, width = float(length_m), float(width_m)
    if not (math.isfinite(length) and length > 0.0 and math.isfinite(width) and width > 0.0):
        raise ValueError("table dimensions must be positive and finite")
    return length, width


def source_transform(
    world_frame: object, table_length_m: object = 2.74, table_width_m: object = 1.525
) -> tuple[float, tuple[float, float, float]] | None:
    """Return ``(yaw_degrees, translation_m)``, or None when ``hope`` adds nothing."""

    frame = normalize_world_frame(world_frame)
    if frame == WORLD_FRAME_HOPE:
        return None
    length, width = _dimensions(table_length_m, table_width_m)
    turns = _CENTER_QUARTER_TURNS[frame]
    return ((90.0, 180.0, -90.0)[turns - 1] if turns else 0.0,
            (length / 2.0, -width / 2.0, 0.0))


def source_to_canonical(
    world_frame: object,
    position_xyz: Sequence[float],
    quaternion_xyzw: Sequence[float],
    table_length_m: object = 2.74,
    table_width_m: object = 1.525,
) -> tuple[tuple[float, float, float], tuple[float, float, float, float]]:
    """Map a metre pose of the selected stream into the canonical table frame.

    The quaternion is passed through component-wise (``q_z(yaw) * q``) without
    normalization, so an invalid all-zero orientation stays invalid.
    """

    frame = normalize_world_frame(world_frame)
    x, y, z = (float(v) for v in position_xyz)
    qx, qy, qz, qw = (float(v) for v in quaternion_xyzw)
    if frame == WORLD_FRAME_HOPE:
        return (x, y, z), (qx, qy, qz, qw)
    length, width = _dimensions(table_length_m, table_width_m)
    turns = _CENTER_QUARTER_TURNS[frame]
    c, s = _YAW[turns]
    hc, hs = _HALF_YAW[turns]
    return ((c * x - s * y + length / 2.0, s * x + c * y - width / 2.0, z),
            (hc * qx - hs * qy, hs * qx + hc * qy, hc * qz + hs * qw, hc * qw - hs * qz))


def world_frame_contract_sha256(
    world_frame: object, table_length_m: object = 2.74, table_width_m: object = 1.525
) -> str:
    """Content-address a selected centre-origin world for the base-pose wire."""

    frame = normalize_world_frame(world_frame)
    transform = source_transform(frame, table_length_m, table_width_m)
    if transform is None:
        raise ValueError("the hope world keeps its own venue receipt")
    document = {
        "schema": "hope.world_frame_selection.v1",
        "world_frame": frame,
        "source_origin": "table_surface_center",
        "target": "table_p1_to_p2_v1",
        "yaw_degrees": transform[0],
        "translation_m": list(transform[1]),
        "attestation": "operator_selected_in_lifecycle_config",
    }
    encoded = json.dumps(document, sort_keys=True, separators=(",", ":"), allow_nan=False)
    return hashlib.sha256(encoded.encode("ascii")).hexdigest()
