"""The releases: each training script gives its run's settings, and the bundle builder replaces the whole actor."""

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


@pytest.mark.parametrize("script, config", [("train_ft48.sh", "ft48_137000"), ("train_ft166.sh", "ft166_196000")])
def test_training_script_gives_the_settings_of_the_released_run(script, config):
    result = subprocess.run(["bash", str(PKG / script)], env={**os.environ, "SUPERMIMIC_PYTHON": "echo"},
                            capture_output=True, text=True, check=True)
    program, *args = result.stdout.split()
    assert program == "train.py"
    got = dict(flatten(asdict(apply_overrides(TrainCfg(), args))))
    want = dict(flatten(json.loads((PKG / f"configs/{config}.json").read_text())))
    assert got["task.direct_rate_zero_at_limit"] is False  # not in the runs' own code; False is how they were trained
    assert {k: got[k] for k in want if k not in RUN_ONLY} == {k: v for k, v in want.items() if k not in RUN_ONLY}


@pytest.mark.parametrize("config, sha256", [
    ("ft48_137000", "1f634507c420042aa447d674c8866d097b872462b0cde4ebdab344a7c0c3dc11"),
    ("ft166_196000", "841d8402ab97225d134f0d5d9bd573adb67a17d8e55f01354deca615a41c46f9")])
def test_question_bank_of_the_recipe_is_the_released_file(config, sha256):
    data = (PKG / json.loads((PKG / f"configs/{config}.json").read_text())["task"]["extra_bank"]).read_bytes()
    if data.startswith(b"version https://git-lfs"):
        pytest.skip("question bank not downloaded: git lfs pull")
    assert hashlib.sha256(data).hexdigest() == sha256


def test_ft166_was_trained_for_the_contract_of_its_own_bundle():
    onnx = pytest.importorskip("onnx")
    policy = PKG / "models/ft166_196000/policy/exported/policy.onnx"
    meta = {p.key: p.value for p in onnx.load(str(policy)).metadata_props}
    assert meta["supermimic_training_iteration"] == "196000"
    assert meta["supermimic_command_clamp"].startswith("target_rel_z=-0.19,")  # the target floor (floor19)
    build_bundle.check_contract(meta, json.loads((PKG / "configs/ft166_196000.json").read_text()),
                                build_bundle.REPO / "hope_training/whole_body_tracking")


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


def test_lineage_leads_from_ft48_to_the_settings_of_ft166():
    import lineage

    stages = lineage.LINEAGE["stages"]
    assert stages[0]["from"] == "ft48" and stages[0]["start"] == 137000
    assert stages[-1]["name"] == "ft166" and stages[-1]["stop"] == 196000
    for before, after in zip(stages, stages[1:]):
        assert (after["from"], after["start"]) == (before["name"], before["stop"])
    for stage in stages:
        got = dict(flatten(asdict(apply_overrides(TrainCfg(), lineage.arguments(stage)))))
        for key in ("task.extra_bank", "task.jam_clip", "sim.actuator_fit"):
            assert not got[key] or (PKG / got[key]).is_file(), got[key]
    want = dict(flatten(json.loads((PKG / "configs/ft166_196000.json").read_text())))
    assert {k: got[k] for k in want if k not in RUN_ONLY} == {k: v for k, v in want.items() if k not in RUN_ONLY}


def test_a_checkpoint_from_another_computer_finds_the_published_actuator_fit():
    from supermimic_hope.core.sim import data_file

    for name in ("assets/actuators/fit8e_train.json", "lineage/assets/fit3_train.json"):
        assert data_file("/not/this/computer/" + Path(name).name) == PKG / name
        assert data_file(name).is_file()
    assert data_file("/not/this/computer/none.json") == Path("/not/this/computer/none.json")


def test_training_names_the_files_a_clone_lacks(tmp_path):
    import train

    pointer, real = tmp_path / "pointer.npz", tmp_path / "real.npz"
    pointer.write_text("version https://git-lfs.github.com/spec/v1\noid sha256:0\nsize 1\n")
    real.write_bytes(b"PK")
    assert train.unavailable([pointer, real, tmp_path / "none.npz"]) == [pointer.resolve(), (tmp_path / "none.npz").resolve()]
    inside = PKG / "assets" / "x.npz"
    assert "missing" in train.how_to_get([inside])
    with pytest.raises(SystemExit, match="none.pt"):
        train.main([f"resume={tmp_path / 'none.pt'}"])
