"""Measure clip and direct teacher solves and cached spline evaluation."""

from argparse import ArgumentParser
from pathlib import Path
import sys

package = Path(__file__).resolve().parents[3] / "hope_training" / "supermimic_hope"
sys.path[:0] = [str(package), str(package / "tools/supergate")]
parser = ArgumentParser(description=__doc__)
parser.add_argument(
    "--assets", required=True, type=Path, help="four-stroke asset folder"
)
parser.add_argument(
    "--bank", required=True, type=Path, help="steady1 direct question bank"
)
parser.add_argument(
    "--output-dir", required=True, type=Path, help="directory for measured output"
)
args = parser.parse_args()
assets = args.assets.resolve()
bank = args.bank.resolve()
d = args.output_dir.resolve()
d.mkdir(parents=True, exist_ok=True)
import json
import runpy
from time import perf_counter_ns
import numpy as np
from window_ik import WindowIK
from supermimic_hope.core.stroke_window import CENTERS, basis

pkg = package
out = {}


def summary(x):
    return {
        "n": len(x),
        "p50_ms": float(np.median(x)),
        "p95_ms": float(np.quantile(x, 0.95)),
        "max_ms": float(max(x)),
        "over_20ms": int((np.array(x) > 20).sum()),
        "over_400ms": int((np.array(x) > 400).sum()),
    }


orig = WindowIK.solve


def bench(self, *a, **kw):
    tic = perf_counter_ns()
    b = orig(self, *a, **kw)
    times.append((perf_counter_ns() - tic) / 1e6)
    return b


WindowIK.solve = bench
for mode, script in [
    ("clip", "build_window_adapter.py"),
    ("direct", "build_direct_window.py"),
]:
    times = []
    file = pkg / "tools/supergate" / script
    args = (
        ["--out", str(d / "bench-clip.npz")]
        if mode == "clip"
        else [
            str(bank),
            str(d / "bench-direct.npz"),
            "--notices",
            "0.3",
            "0.4",
            "--aim-xy",
            "2.635",
            "0.0",
        ]
    )
    sys.argv = [
        str(file),
        *args,
        "--per-family",
        "8",
        "--assets",
        str(assets),
        "--mesh-drift-calibration",
        str(pkg / "assets/landing_window/mesh_drift.json"),
        "--recovery-weight",
        "1",
    ]
    tic = perf_counter_ns()
    runpy.run_path(str(file), run_name="__main__")
    out[mode] = dict(
        per_solve=summary(times), builder_total_s=(perf_counter_ns() - tic) / 1e9
    )
    print(mode, out[mode], flush=True)
# Loaded row/clock-specific coefficients. Evaluate q,dq offsets using the same training basis.
with np.load(pkg / "assets/landing_window/clip_recovery_sample.npz") as z:
    coeff = z["coeff"]
    ids = z["ids"]
byid = dict(zip(ids, coeff))
centers = np.asarray(CENTERS)
offsets = np.linspace(-0.235, 0.235, len(ids))


def run(i):
    b, v, _ = basis(offsets[i], centers, np.maximum)
    c = byid[ids[i]]
    return b @ c, v @ c


for i in range(len(ids)):
    run(i)
times = []
for j in range(8192):
    i = j % len(ids)
    tic = perf_counter_ns()
    run(i)
    times.append((perf_counter_ns() - tic) / 1e6)
out["cached_spline_q_dq"] = summary(times)
print("cached", out["cached_spline_q_dq"], flush=True)
(d / "bench.json").write_text(json.dumps(out, indent=2))
