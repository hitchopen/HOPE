"""The v1.0 release: the training script gives ft48's settings, and the bundle builder replaces the whole actor."""

from dataclasses import asdict
from pathlib import Path
import hashlib
import json
import os
import subprocess
import sys

import pytest

pytest.importorskip("mujoco_warp")
PKG = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(PKG), str(PKG / "tools")]
import build_bundle  # noqa: E402
from supermimic_hope.core.trainer import TrainCfg  # noqa: E402
from train import apply_overrides  # noqa: E402

RELEASE = json.loads((PKG / "configs/ft48_137000.json").read_text())
RUN_ONLY = {"resume", "max_iterations", "run_name"}  # which run it was, not how it was trained


def flatten(node, prefix=""):
    for key, value in node.items():
        if isinstance(value, dict):
            yield from flatten(value, f"{prefix}{key}.")
        else:
            yield prefix + key, list(value) if isinstance(value, tuple) else value


def test_training_script_gives_the_settings_of_the_released_run():
    result = subprocess.run(["bash", str(PKG / "train_ft48.sh")], env={**os.environ, "SUPERMIMIC_PYTHON": "echo"},
                            capture_output=True, text=True, check=True)
    script, *args = result.stdout.split()
    assert script == "train.py"
    got = dict(flatten(asdict(apply_overrides(TrainCfg(), args))))
    want = dict(flatten(RELEASE))
    assert got["task.direct_rate_zero_at_limit"] is False  # newer than ft48; False is how it was trained
    assert {k: got[k] for k in want if k not in RUN_ONLY} == {k: v for k, v in want.items() if k not in RUN_ONLY}


def test_question_bank_of_the_recipe_is_the_released_file():
    bank = PKG / RELEASE["task"]["extra_bank"]
    assert hashlib.sha256(bank.read_bytes()).hexdigest() == "1f634507c420042aa447d674c8866d097b872462b0cde4ebdab344a7c0c3dc11"


def test_bundle_builder_replaces_every_actor_weight_and_the_normalizer():
    np = pytest.importorskip("numpy")
    onnx = pytest.importorskip("onnx")
    ort = pytest.importorskip("onnxruntime")
    import torch

    from supermimic_hope.core.nets import OBS, Actor

    active = torch.ones(31)
    active[list(build_bundle.PASSIVE)] = 0.0
    torch.manual_seed(3)
    actor = Actor(RELEASE["frames"], tuple(RELEASE["actor_hidden"]), active)
    with torch.no_grad():  # unlike the released weights everywhere, the normalizer included
        actor.net[-1].weight.mul_(50.0)
        actor.norm.mean.normal_()
        actor.norm.var.uniform_(0.5, 2.0)
        actor.norm.std.copy_(actor.norm.var.sqrt())
    actor.eval()
    model = onnx.load(str(build_bundle.TEMPLATE / "exported/policy.onnx"))
    build_bundle.replace_actor(model, actor.state_dict())
    session = ort.InferenceSession(model.SerializeToString(), providers=["CPUExecutionProvider"])
    x = np.random.default_rng(0).normal(size=(1, OBS * RELEASE["frames"])).astype(np.float32)
    got = session.run(["actions"], {"obs": x, "time_step": np.zeros((1, 1), np.float32)})[0]
    want = actor.flat_forward(torch.from_numpy(x)).detach().numpy()
    assert np.abs(want).max() > 0.1
    np.testing.assert_allclose(got, want, atol=1e-4)
    with pytest.raises(SystemExit, match="layout|template"):
        build_bundle.replace_actor(model, Actor(RELEASE["frames"], (64, 32), active).state_dict())


@pytest.mark.parametrize("change, message", [({"frames": 5}, "history"), ({"side_bounds": [-0.58, -0.275, 0.1]}, "split"),
                                             ({"assets": "assets/venue_tuple"}, "manifest")])
def test_bundle_builder_stops_on_another_contract(change, message):
    onnx = pytest.importorskip("onnx")
    model = onnx.load(str(build_bundle.TEMPLATE / "exported/policy.onnx"))
    meta = {p.key: p.value for p in model.metadata_props}
    root = build_bundle.REPO / "hope_training/whole_body_tracking"
    build_bundle.check_contract(meta, RELEASE, root)
    config = json.loads(json.dumps(RELEASE))
    for key, value in change.items():
        (config if key in config else config["task"])[key] = value
    with pytest.raises(SystemExit, match=message):
        build_bundle.check_contract(meta, config, root)
