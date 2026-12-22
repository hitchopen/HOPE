"""Fit family-specific signed landing corrections on paired mesh replay of development shots."""

import argparse
import hashlib
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from supermimic_hope.core.landing_timing import ARRIVAL_OFFSETS


def fit(data):
    if not np.allclose(data["offsets_s"], ARRIVAL_OFFSETS, rtol=0, atol=1e-8):
        raise ValueError("calibrate at -40, -20, 0, 20 and 40 ms")
    predicted, measured = data["analytic"], data["xy"]
    error = (measured - measured[:, 2:3]) - (predicted - predicted[:, 2:3])
    usable = np.isfinite(error).all(-1) & data["hit"] & data["hit"][:, 2:3]
    bias, counts = [], []
    for family in range(4):
        rows = (data["family"] == family)[:, None] & usable
        if min(rows.sum(0)) < 8:
            raise ValueError(f"too few finite contact pairs for stroke family {family}")
        bias.append([np.median(error[rows[:, k], k], axis=0).tolist() for k in range(5)])
        counts.append(rows.sum(0).tolist())
    return dict(version=1, offsets_s=ARRIVAL_OFFSETS, bias_m=bias, counts=counts)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pairs", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    with np.load(args.pairs) as pairs:
        result = fit(pairs)
    result["pairs_sha256"] = hashlib.sha256(args.pairs.read_bytes()).hexdigest()
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
