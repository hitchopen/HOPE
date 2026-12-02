"""Build a deployment bundle (exported/policy.onnx + params/deploy.yaml) of a ``train.py`` checkpoint, without Isaac.

    python tools/build_bundle.py <model_N.pt> <new dir> [template=<policy dir>] [weights=ema|raw]

The result is the two-file policy directory that ``run_gate3.sh --policy-dir`` and the package builder take.

The Runner needs more than the network: joint tables, limits, the hitter_pure contract, the strike box, the
forehand | backhand split and the reference clips. All of it belongs to the task, not to a checkpoint, so it is
taken from a template bundle, by default the released ft48_137000. Only the actor's weights, its observation
normalizer and the entries that name the checkpoint are replaced. Built from ft48's own checkpoint
(model_137000.pt, sha256 1a4d6329...) the result is the released policy.onnx, byte for byte.

That only holds while the checkpoint was trained for the template's contract, so the tool stops when the history
length, the network shape, the motion assets or the forehand | backhand split (``task.side_bounds[1]``) differ.
The strike plane (0.58 m ahead of the station) and the lateral reach (-0.92..+0.64 m) are the template's and are
NOT checked: a policy trained for another geometry needs another template.

``actor_probe.npz`` (a random input and the actor's answer) is written next to the two files, and the tool ends
with ``check_gate3_bundle.py``, which compares the ONNX with the checkpoint on random inputs.
"""

from __future__ import annotations

import hashlib
import sys
from pathlib import Path

PKG = Path(__file__).resolve().parents[1]
REPO = PKG.parents[1]
sys.path.insert(0, str(PKG))
import train  # noqa: E402,F401 -- adds the pinned dependency directory (onnxruntime) to sys.path

TEMPLATE = REPO / "a3_deploy/a3_deploy_example/models/foxglove_policies/model137000/ft48_137000/policy"
PASSIVE = (11, 16)  # head yaw, head pitch: the action is zero


def sha256(path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def check_contract(meta: dict, config: dict, assets_root: Path) -> None:
    """Stop when the checkpoint was trained for another contract than the template's."""
    task = config["task"]
    if int(config["frames"]) != int(meta["obs_frame_history"]):
        raise SystemExit(f"history length: checkpoint {config['frames']}, template {meta['obs_frame_history']}")
    split = float(task["side_bounds"][1])
    if abs(split - float(meta["hitter_pure_swing_side_split_y"])) > 1e-9:
        raise SystemExit(f"forehand | backhand split: checkpoint {split}, template "
                         f"{meta['hitter_pure_swing_side_split_y']}")
    manifest = assets_root / task["assets"] / "manifest.json"
    if not manifest.is_file():
        raise SystemExit(f"motion manifest of the checkpoint is missing: {manifest}")
    if sha256(manifest) != meta["hitter_pure_motion_manifest_sha256"]:
        raise SystemExit(f"motion assets: {manifest} is not the template's motion set")


def replace_actor(model, state: dict) -> None:
    """Write the actor's tensors over the template graph's, requiring the same names and shapes."""
    import numpy as np
    from onnx import numpy_helper

    values = {f"actor.{k}": v.detach().cpu().numpy() for k, v in state.items()}
    # RunningNorm divides by (std + eps); the exporter folded that sum into one constant, the second input of the
    # Div fed by (x - actor.norm.mean).
    sub = [n for n in model.graph.node if n.op_type == "Sub" and "actor.norm.mean" in n.input]
    div = [n for n in model.graph.node if n.op_type == "Div" and sub and n.input[0] == sub[0].output[0]]
    if len(sub) != 1 or len(div) != 1:
        raise SystemExit("template graph: observation normalizer not found")
    from supermimic_hope.core.dynamics import RunningNorm

    values[div[0].input[1]] = (state["norm.std"].detach().cpu() + RunningNorm(1).eps).numpy()
    slots = {t.name: t for t in model.graph.initializer}
    expected = {name for name in slots if name.startswith("actor.")} | {div[0].input[1]}
    given = {name for name in values if name.startswith("actor.net.") or name in expected}
    if given != expected:
        raise SystemExit(f"network layout differs from the template: {sorted(given ^ expected)}")
    for name in sorted(expected):
        old, new = numpy_helper.to_array(slots[name]), values[name]
        if old.shape != new.shape or old.dtype != new.dtype:
            raise SystemExit(f"{name}: checkpoint {new.shape} {new.dtype}, template {old.shape} {old.dtype}")
        slots[name].CopyFrom(numpy_helper.from_array(np.ascontiguousarray(new), name))


def build(checkpoint: Path, output: Path, template: Path = TEMPLATE, weights: str = "ema") -> Path:
    import numpy as np
    import onnx
    import torch
    import yaml

    from supermimic_hope.core.nets import OBS, Actor

    source, deploy_path = template / "exported/policy.onnx", template / "params/deploy.yaml"
    deploy = yaml.safe_load(deploy_path.read_text())
    if deploy["provenance"]["policy_sha256"] != sha256(source):
        raise SystemExit(f"template {template}: deploy.yaml does not belong to its policy.onnx")
    payload = torch.load(checkpoint, map_location="cpu", weights_only=False)
    if payload.get("format") != "supermimic_hope_core_v1":
        raise SystemExit(f"{checkpoint} is not a supermimic_hope core checkpoint")
    config = payload["config"]
    model = onnx.load(str(source))
    meta = {p.key: p.value for p in model.metadata_props}
    check_contract(meta, config, REPO / "hope_training/whole_body_tracking")

    key = "actor_ema" if weights == "ema" and "actor_ema" in payload else "actor"
    active = torch.ones(31)
    active[list(PASSIVE)] = 0.0
    actor = Actor(int(config["frames"]), tuple(config["actor_hidden"]), active)
    actor.load_state_dict(payload[key])
    actor.eval()
    replace_actor(model, actor.state_dict())

    checkpoint_sha, averaged = sha256(checkpoint), "polyak_average" if key == "actor_ema" else "raw_iterate"
    changes = {
        "run_path": checkpoint.parent.name, "hitter_pure_checkpoint_sha256": checkpoint_sha,
        "supermimic_training_backend": str(payload["format"]),
        "supermimic_training_iteration": str(payload["iteration"]), "supermimic_actor_weights": averaged,
    }
    for entry in model.metadata_props:
        if entry.key in changes:
            entry.value = changes.pop(entry.key)
    if changes:
        raise SystemExit(f"template metadata lacks {sorted(changes)}")

    output.mkdir(parents=True, exist_ok=False)
    (output / "exported").mkdir()
    (output / "params").mkdir()
    target = output / "exported/policy.onnx"
    onnx.save(model, str(target))
    deploy["provenance"].update(
        policy_sha256=sha256(target), checkpoint_sha256=checkpoint_sha, checkpoint=str(checkpoint),
        export_source="supermimic_hope/tools/build_bundle.py", training_backend=str(payload["format"]),
        actor_weights=averaged)
    (output / "params/deploy.yaml").write_text(yaml.safe_dump(deploy, sort_keys=False))
    x = np.random.default_rng(0).normal(size=(1, OBS * int(config["frames"]))).astype(np.float32)
    np.savez(output / "actor_probe.npz", obs=x, actions=actor.flat_forward(torch.from_numpy(x)).detach().numpy())
    return target


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    paths = [a for a in argv if "=" not in a]
    opts = dict(a.split("=", 1) for a in argv if "=" in a)
    if len(paths) != 2 or set(opts) - {"template", "weights"} or opts.get("weights", "ema") not in ("ema", "raw"):
        raise SystemExit(__doc__)
    checkpoint, output = Path(paths[0]).resolve(), Path(paths[1]).resolve()
    if output.exists():
        raise SystemExit(f"refusing to overwrite {output}")
    template = Path(opts["template"]).resolve() if "template" in opts else TEMPLATE
    target = build(checkpoint, output, template, opts.get("weights", "ema"))
    print(f"[bundle] wrote {output} (policy.onnx sha256 {sha256(target)})")
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import check_gate3_bundle

    check_gate3_bundle.main([str(output), str(checkpoint)])


if __name__ == "__main__":
    main()
