"""Rank future waist roll/pitch limit events from the first 100 ms of a frozen Supergate stroke."""

import argparse
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
from scipy.stats import rankdata
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from supermimic_hope.core.stroke_window import STROKE_JOINTS, STROKE_SPEED, recovery_phase


def range_cost(q, velocity, lo, hi, lookahead, margin):
    def intrusion(position):
        return np.maximum(0.0, np.maximum(lo + margin - position, position - hi + margin))

    breach = np.maximum(intrusion(q), intrusion(q + lookahead * velocity))
    return 1.0 - np.exp(-np.square(breach / 0.02).sum(axis=1))


def score_shot(samples, joint_map, waist, lo, hi, ready, tolerance):
    t = samples[:, 1].astype(float)
    early = (t >= 0.04) & (t <= 0.10)
    future = (t > 0.10) & (t <= 0.50)
    dt = np.diff(t)
    if (t[0] > 0 or t[-1] < 0.49 or early.sum() < 8 or not future.any()
            or (dt <= 0).any() or (dt > 0.0052).any()):
        return None

    q = samples[:, 10:41][:, joint_map].astype(float)
    angles = q[:, waist]
    exceeded = (np.maximum(lo - angles, angles - hi) > tolerance).any(axis=1)
    if exceeded[t <= 0.10].any():
        return None
    # Native stroke records contain poses and motor fractions. Backward differences use past poses only.
    rate = np.diff(q, axis=0, prepend=q[:1]) / np.r_[0.005, dt][:, None]
    phase = recovery_phase(t[early])
    rate = rate[early]
    angles, waist_rate = angles[early], rate[:, waist]
    excess_speed = np.maximum(np.abs(rate[:, STROKE_JOINTS]) / STROKE_SPEED - (1 - 0.85 * phase[:, None]), 0)
    distance = np.maximum(abs(angles + 0.08 * waist_rate - ready) - 0.04, 0) / 0.12
    recovery = phase * ((np.sqrt(1 + excess_speed**2) - 1).mean(axis=1) + (np.sqrt(1 + distance**2) - 1).mean(axis=1))
    old = range_cost(angles, waist_rate, lo, hi, 0.02, 0.02)
    new = 2 * range_cost(angles, waist_rate, lo, hi, 0.08, 0.035) + 4 * recovery
    return bool(exceeded[future].any()), old.mean(), new.mean()


def rank_auc(scores, labels):
    positives = int(labels.sum())
    negatives = len(labels) - positives
    if not positives or not negatives:
        return None
    return float((rankdata(scores)[labels].sum() - positives * (positives + 1) / 2) / (positives * negatives))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="nominal, single-policy suite directory with 5 ms stroke traces")
    parser.add_argument("policy", type=Path, help="exact policy bundle used by the recorded run")
    args = parser.parse_args()
    receipt = json.loads((args.run / "run.json").read_text())
    deploy = (args.policy / "params/deploy.yaml").read_bytes()
    groups = receipt["policy_groups"]
    if (receipt["return_code"] != 0 or len(groups) != 1
            or groups[0]["policy_sha256"] != hashlib.sha256((args.policy / "exported/policy.onnx").read_bytes()).hexdigest()
            or groups[0]["deploy_sha256"] != hashlib.sha256(deploy).hexdigest()):
        parser.error("a completed run and its exact actor and deploy configuration are required")
    config = yaml.safe_load(deploy)
    action = config["contracts"]["action"]
    joints = config["actions"]["JointPositionAction"]
    waist = [joints["joint_names"].index(name) for name in ("waist_roll_joint", "waist_pitch_joint")]
    lo, hi = (np.asarray(action[key])[waist] for key in ("hard_lower_rad", "hard_upper_rad"))
    rows = []
    for shard in range(receipt["environments"]):
        trace = np.fromfile(args.run / f"env-{shard}-stroke.bin", dtype=np.float32).reshape(-1, 72)
        for shot in np.unique(trace[:, 0]):
            scores = score_shot(trace[trace[:, 0] == shot], config["joint_ids_map"], waist, lo, hi,
                                np.asarray(joints["offset"])[waist], action["actual_q_hard_tolerance_rad"])
            if scores is not None:
                rows.append(scores)
    labels, old, new = np.asarray(rows).reshape(-1, 3).T
    labels = labels.astype(bool)
    result = dict(predictable_shots=len(rows), later_waist=int(labels.sum()),
                  old_auc=rank_auc(old, labels), new_auc=rank_auc(new, labels))
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
