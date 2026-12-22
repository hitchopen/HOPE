"""Check a bundle of ``build_bundle.py`` against its checkpoint (needs onnxruntime, no Isaac).

    python tools/check_gate3_bundle.py <bundle dir> [<checkpoint.pt>]

Verifies the deploy.yaml/ONNX hash binding, the input/output layout, and that the ONNX
``actions`` equal the checkpoint's actor (averaged unless the bundle says raw) on random input.
"""

from __future__ import annotations

import hashlib
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import train  # noqa: E402,F401 -- adds the pinned dependency directory (onnxruntime) to sys.path


def main(argv=None):
    import numpy as np
    import onnx
    import onnxruntime as ort
    import torch
    import yaml

    from supermimic_hope.core.nets import OBS, Actor

    argv = sys.argv[1:] if argv is None else argv
    bundle = Path(argv[0])
    onnx_path, deploy = bundle / "exported/policy.onnx", yaml.safe_load((bundle / "params/deploy.yaml").read_text())
    sha = hashlib.sha256(onnx_path.read_bytes()).hexdigest()
    if deploy["provenance"]["policy_sha256"] != sha:
        raise SystemExit("deploy.yaml policy_sha256 does not match exported/policy.onnx")
    model = onnx.load(str(onnx_path))
    meta = {p.key: p.value for p in model.metadata_props}
    frames = int(meta["obs_frame_history"])
    session = ort.InferenceSession(str(onnx_path), providers=["CPUExecutionProvider"])
    shape = session.get_inputs()[0].shape
    if shape != [1, OBS * frames] or deploy["contracts"]["actor_observation"]["total_dim"] != OBS * frames:
        raise SystemExit(f"observation layout mismatch: onnx {shape}, frames {frames}")
    checkpoint = Path(argv[1]) if len(argv) > 1 else Path(deploy["provenance"]["checkpoint"])
    if hashlib.sha256(checkpoint.read_bytes()).hexdigest() != deploy["provenance"]["checkpoint_sha256"]:
        raise SystemExit("checkpoint does not match deploy.yaml checkpoint_sha256")
    payload = torch.load(checkpoint, map_location="cpu", weights_only=False)
    active = torch.ones(31)
    active[[11, 16]] = 0.0
    actor = Actor(frames, tuple(payload["config"]["actor_hidden"]), active)
    actor.load_state_dict(payload["actor" if meta["supermimic_actor_weights"] == "raw_iterate" else "actor_ema"])
    actor.eval()
    actor.set_follow(False)  # the rewrite of a revised stroke's frames is checked against the loop below, not against itself
    # The graph's own bounds (ft166_196000 and ft224_209000 have a command clamp), from its metadata
    lo, hi = torch.full((OBS,), -1e9), torch.full((OBS,), 1e9)
    act_lo, act_hi = torch.full((31,), -1e9), torch.full((31,), 1e9)
    clamp = meta.get("supermimic_command_clamp", "none")
    if clamp != "none":
        parts = dict(part.split("=") for part in clamp.split(";"))
        z, v = [float(c) for c in parts["target_rel_z"].split(",")], [float(c) for c in parts["target_vel"].split(",")]
        lo[105], hi[105] = z
        lo[106:109], hi[106:109] = torch.tensor(v[0::2]), torch.tensor(v[1::2])
    if meta.get("supermimic_waist_roll_limit_rad", "none") != "none":
        from supermimic_hope import a3

        j, limit = list(a3.JOINTS).index("waist_roll_joint"), float(meta["supermimic_waist_roll_limit_rad"])
        act_lo[j], act_hi[j] = (-limit - a3.DEFAULT_Q[j]) / a3.ACTION_SCALE[j], (limit - a3.DEFAULT_Q[j]) / a3.ACTION_SCALE[j]
    lo, hi = lo.repeat(frames)[None], hi.repeat(frames)[None]
    # Command rules inside the graph (nets.py follow_history, hold_late, restart_revised), written out frame by frame here
    follow = meta.get("supermimic_history_follow", "none")
    if follow != "none":
        head, *rest = follow.split(";")
        opts = dict(part.split("=") for part in rest)
        dt, window, z_step = float(opts["dt"]), float(opts["window"]), float(head.split("place_z_step>")[1].split(",")[0])

    hold = meta.get("supermimic_late_hold", "none")  # ft224_209000: nets.hold_late
    if hold != "none":
        parts, *rest = hold.split(";")
        rest = dict(r.split("=") for r in rest)
        hold_bounds = [float(v) for v in rest.pop("bounds", "").split("/") if v]
        hk = {k: float(v) for k, v in rest.items()}
        dt = hk["dt"]

    def held(row):
        f = row.reshape(frames, OBS).astype(np.float64)
        out, new = f.copy(), f[-1]
        if not -0.10 < new[109] < 1.0:
            return row
        late = [i for i in range(frames) if f[i, 109] < 1.0 and abs(f[i, 109] - new[109] - (frames - 1 - i) * hk["dt"]) < hk["window"] and np.float32(f[i, 109]) <= np.float32(hk["floor"])]  # the graph compares in float32
        if not late:
            return row
        h = late[0]
        for i in late:
            if "place" in parts.split(","):
                out[i, 103:105] = (f[h, 103:105] - f[h, 101:103]) + f[i, 101:103]
                out[i, 105] -= sum(d for d in (f[j + 1, 105] - f[j, 105] for j in range(h, i)) if abs(d) > hk["z_step"])
            if "side" in parts.split(","):
                yh, y = f[h, 104] - f[h, 102], out[i, 104] - f[i, 102]
                lo = max([b for b in hold_bounds if np.float32(b) < np.float32(yh)], default=-9.0)
                hi = min([b for b in hold_bounds if np.float32(b) >= np.float32(yh)], default=9.0)
                if np.float32(y) < np.float32(lo):
                    out[i, 104] = lo + 0.002 + f[i, 102]
                elif np.float32(y) > np.float32(hi):
                    out[i, 104] = hi - 0.002 + f[i, 102]
            if "velocity" in parts.split(","):
                out[i, 106:109] = f[h, 106:109]
            if "clock" in parts.split(","):
                out[i, 109] = f[h, 109] - (i - h) * hk["dt"]
        return out.reshape(1, -1).astype(np.float32)

    restart = meta.get("supermimic_restart", "none")  # ft224_209000: nets.restart_revised, after the hold
    if restart != "none":
        rk = {k: float(v) for k, v in (r.split("=") for r in restart.split(";"))}

    def restarted(row):
        f = np.asarray(row, np.float32).reshape(frames, OBS).copy()
        c = f[:, 109].copy()
        jumps = [i for i in range(frames - 1) if rk["floor"] < c[i] < 1.0 and -0.10 < c[i + 1] < 1.0 and np.float32(c[i] - c[i + 1] - np.float32(rk["dt"])) > np.float32(rk["step"])]
        if rk.get("chain", 0):  # only steps in two or more consecutive ticks; the oldest pair counts as one of a chain
            jumps = [i for i in jumps if i == 0 or i - 1 in jumps or i + 1 in jumps]
        if jumps:
            for i in range(jumps[-1] + 1):
                if 0.0 < c[i] < 1.0:
                    f[i, 109] = rk["hold_tts"]
        return f.reshape(1, -1)

    def followed(row):
        if hold != "none":
            return restarted(held(row)) if restart != "none" else held(row)
        if follow == "none":
            return row
        f = row.reshape(frames, OBS).astype(np.float64)
        out, new = f.copy(), f[-1]
        for i in range(frames - 1):
            want = new[109] + (frames - 1 - i) * dt
            if f[i, 109] < 1.0 and -0.05 < new[109] < 1.0 and abs(f[i, 109] - want) < window:
                out[i, 103:105] += (new[103:105] - new[101:103]) - (f[i, 103:105] - f[i, 101:103])
                out[i, 105] += sum(d for d in (f[j + 1, 105] - f[j, 105] for j in range(i, frames - 1)) if abs(d) > z_step)
                out[i, 106:109] = new[106:109]
                out[i, 109] = want
        return out.reshape(1, -1).astype(np.float32)

    x = np.random.default_rng(1).normal(size=(8, 1, OBS * frames)).astype(np.float32)
    x[4:, :, 105::OBS] *= 4.0  # commands beyond the clamp
    if follow != "none" or hold != "none":  # rows that look like strokes: a clock counting down, with a revision of the time in three of them
        for k in range(2, 8):
            clock = 0.05 * k + dt * np.arange(frames - 1, -1, -1)
            clock[: frames - 2 - k % 3] += 0.03 * (k % 4) - 0.04
            if restart != "none" and k >= 5:  # a stroke in preparation whose strike jumps 70 ms earlier, in one step or in two, or 130 ms in one
                clock = 0.19 + 0.02 * k + dt * np.arange(frames - 1, -1, -1)
                clock[: frames - 2 - k % 3] += 0.07 if k == 6 else 0.13
                if k == 5:
                    clock[: frames - 3 - k % 3] += 0.06
            x[k, 0, 109::OBS] = clock
    error, changed = 0.0, 0.0
    for row in x:
        got = session.run(["actions"], {"obs": row, "time_step": np.zeros((1, 1), np.float32)})[0]
        raw = actor.flat_forward(torch.from_numpy(row))
        want = torch.maximum(torch.minimum(actor.flat_forward(torch.maximum(torch.minimum(torch.from_numpy(followed(row)), hi), lo)), act_hi), act_lo)
        error = max(error, float(np.abs(got - want.detach().numpy()).max()))
        changed = max(changed, float((want - raw).abs().max()))
    if error > 1e-4:
        raise SystemExit(f"ONNX actions differ from the actor by {error}")
    outputs = {o.name: o.shape for o in session.get_outputs()}
    print(f"[bundle] OK frames={frames} weights={meta['supermimic_actor_weights']} iteration="
          f"{meta['supermimic_training_iteration']} clips={meta.get('clip_seg_lengths')} "
          f"max |onnx - torch| = {error:.2e} command clamp={clamp} waist roll limit="
          f"{meta.get('supermimic_waist_roll_limit_rad', 'none')} history follow={follow} late hold={hold} restart={restart} (largest change by the bounds on the probe {changed:.3f})")
    print(f"[bundle] outputs {outputs}")
    for key in ("hitter_pure_training_recipe", "hitter_pure_runtime_contract", "hitter_pure_target_sample_contract",
                "hitter_pure_station_contract", "clip_strike_phases", "hitter_pure_pos_range_per_clip",
                "hitter_pure_vel_range_per_clip", "hitter_pure_base_target_range", "hitter_pure_hold_pose_contract"):
        print(f"[bundle] {key} = {meta.get(key)}")


if __name__ == "__main__":
    main()
