"""Repeat the fine-tuning steps from ft48_137000 to ft166_196000 and on to ft224_209000, one at a time.

    python tools/lineage.py                          # the steps in order, what each changed, and missing files
    python tools/lineage.py ft71 [key=value ...]     # train one step

The steps and their settings are in configs/ft166_lineage.json (ft48 to ft166) and configs/ft224_lineage.json (ft166
to ft224); docs/FT224_209000_EN.md explains them. A step continues the newest checkpoint of the step before it
(logs/supermimic/*_lineage_<step>/model_<N>.pt). Where there is none it takes the released one, which exists for
ft48, ft165, ft166 and ft200 only. ``resume=<model.pt>`` picks another.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG))
import train  # noqa: E402

STAGES = [s for name in ("ft166", "ft224") for s in json.loads((PKG / f"configs/{name}_lineage.json").read_text())["stages"]]
RELEASED = {"ft48": "models/ft48_137000/model_137000.pt", "ft165": "lineage/ft165_195000/model_195000.pt",
            "ft166": "models/ft166_196000/model_196000.pt", "ft200": "lineage/ft200_205000/model_205000.pt"}


def start_checkpoint(stage: dict) -> Path:
    own = sorted((PKG / "logs/supermimic").glob(f"*_lineage_{stage['from']}/model_{stage['start']}.pt"))
    if own:
        return own[-1]
    if stage["from"] in RELEASED:
        return PKG / RELEASED[stage["from"]]
    raise SystemExit(f"{stage['name']} continues {stage['from']} {stage['start']}: train {stage['from']} first "
                     f"(python tools/lineage.py {stage['from']}) or give resume=<model_{stage['start']}.pt>")


def arguments(stage: dict) -> list[str]:
    """The step's settings as train.py arguments (all but the checkpoint to continue)."""
    settings = [f"{k}={v if isinstance(v, str) else json.dumps(v)}" for k, v in stage["settings"].items()]
    return [f"run_name=lineage_{stage['name']}", f"max_iterations={stage['stop']}", *settings]


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    stages = {s["name"]: s for s in STAGES}
    if not argv:
        for s in stages.values():
            print(f"{s['name']:6} {s['from']:>5} {s['start']} -> {s['stop']}  {s['change']}")
        files = {v for s in stages.values() for v in s["settings"].values() if isinstance(v, str)} | set(RELEASED.values())
        print(train.how_to_get(train.unavailable(PKG / f for f in sorted(files))) or "every file of these steps is here")
        return
    if argv[0] not in stages:
        raise SystemExit(f"unknown step {argv[0]!r}: {', '.join(stages)}")
    args = arguments(stages[argv[0]])
    if not any(a.startswith("resume=") for a in argv[1:]):
        args.append(f"resume={start_checkpoint(stages[argv[0]])}")
    train.main(args + argv[1:])


if __name__ == "__main__":
    main()
