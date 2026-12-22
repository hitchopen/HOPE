"""Compare two teacher references with identical FT89 actor inputs."""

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
parser.add_argument("--actor", required=True, type=Path, help="frozen FT89 ONNX export")
args = parser.parse_args()
assets = args.assets.resolve()
bank = args.bank.resolve()
d = args.output_dir.resolve()
d.mkdir(parents=True, exist_ok=True)
actor = args.actor.resolve()
import json, hashlib
import numpy as np
import torch, onnx, onnxruntime as ort
from build_direct_window import task_for, sample
from window_ik import WindowIK

p = package
new = p / "assets/landing_window/direct_recovery_sample.npz"
old = p / "assets/landing_window/direct_sample.npz"
with np.load(new) as f, np.load(old) as b, np.load(bank) as z:
    assert np.array_equal(f["ids"], b["ids"]) and np.array_equal(f["ticks"], b["ticks"])
    tick = int(np.flatnonzero(f["ticks"] == 20)[0])
    use = np.flatnonzero(f["accepted"][:, tick] & b["accepted"][:, tick])
    ids = f["ids"][use]
    fam = z["family"][ids]
    ids = np.concatenate([ids[fam == i][:6] for i in range(4)])
    row = np.searchsorted(np.flatnonzero(z["qualified"]), ids)
m = WindowIK().m
poses = []
frames = []
for overlay in (old, new):
    torch.manual_seed(119)
    task = task_for(bank, assets, len(ids), m, overlay)
    # Use an evolving but identical physical state and last action when comparing observation construction.
    seq = sample(task, row, np.arange(-6, 4), 20)
    poses.append(seq)
    series = []
    for k in range(10):
        task.k.fill_(60 - 6 + k)
        task._tape = None
        tape = task.tape()
        series.append(
            task.frame(
                torch.tensor(poses[0][:, k]),
                torch.zeros_like(task.q0),
                tape,
                noise=False,
            )
        )
    frames.append(torch.stack(series, dim=1).numpy())
g = onnx.load(actor)
deps = {y: n.input for n in g.graph.node for y in n.output}


def ancestors(v):
    seen = set()
    left = [v]
    while left:
        key = left.pop()
        if key in seen:
            continue
        seen.add(key)
        left.extend(deps.get(key, ()))
    return sorted(seen & {a.name for a in g.graph.input})


opts = ort.SessionOptions()
opts.intra_op_num_threads = opts.inter_op_num_threads = 1
sess = ort.InferenceSession(str(actor), opts, providers=["CPUExecutionProvider"])
delta = []
refdelta = []
for x, y in zip(frames[0], frames[1]):
    prev = sess.run(
        ["actions", "joint_pos"],
        dict(obs=x.reshape(1, -1), time_step=np.array([[50]], "f")),
    )
    fresh = sess.run(
        ["actions", "joint_pos"],
        dict(obs=y.reshape(1, -1), time_step=np.array([[65]], "f")),
    )
    delta.append(abs(prev[0] - fresh[0]).max())
    refdelta.append(abs(prev[1] - fresh[1]).max())
out = dict(
    sha256=hashlib.sha256(actor.read_bytes()).hexdigest(),
    rows=len(ids),
    frames_per_history=10,
    ref_pos_delta_max_rad=float(
        abs(poses[0][:, :, 13:44] - poses[1][:, :, 13:44]).max()
    ),
    input_max_delta=float(abs(frames[0] - frames[1]).max()),
    action_max_delta=float(max(delta)),
    aux_jpos_delta_max=float(max(refdelta)),
    deps={a.name: ancestors(a.name) for a in g.graph.output},
)
assert (
    out["ref_pos_delta_max_rad"] > 0
    and out["input_max_delta"] == out["action_max_delta"] == 0
    and out["aux_jpos_delta_max"] > 0
)
print(json.dumps(out, indent=2))
(d / "io-results.json").write_text(json.dumps(out, indent=2))
