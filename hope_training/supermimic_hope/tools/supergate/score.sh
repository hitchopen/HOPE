#!/usr/bin/env bash
# Score a deployment bundle on a Supergate suite (host or `hope` container).
#
#   tools/supergate/score.sh <policy dir> [suite=main] [threads=12] [new output dir]
#
# policy dir: exported/policy.onnx + params/deploy.yaml, e.g. the released ft48_137000/policy or what
#   tools/build_bundle.py wrote for your own checkpoint.
# suite: main, outer, mixed-long, slow-tail, or a suite directory (e.g. from tools/field/make_suite.py).
# output: default logs/supergate/scores/<suite>_<first 8 digits of the policy's sha256>; never overwritten.
#
# Needs logs/supergate/tree (assemble.sh) and logs/supergate/ready_stand.npz (make_ready_state.py); see the guide in
# docs/. The result is deterministic: the same bundle scores the same count twice. The geometry and the lateral
# bands are the v1.0 contract's; a policy trained for another one needs SUPERGATE_SPLIT / SUPERGATE_REACH:
#   robot 0.58 m behind the table edge, strike plane on the edge; forehand | backhand split -0.34 m;
#   reach -0.92 .. +0.64 m; the 0.847 kg gripper on the robot's left hand (SUPERGATE_HAND=bare: the MJCF's hand).
# SUPERGATE_PYTHON: the interpreter with MuJoCo assemble.sh built for (default <repository>/.venv/bin/python).
set -euo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PKG="$(cd -- "$HERE/../.." && pwd)"
REPO="$(cd -- "$PKG/../.." && pwd)"
BUNDLE="$(realpath "${1:?usage: score.sh <policy dir> [suite] [threads] [output dir]}")"
SUITE="${2:-main}"; THREADS="${3:-12}"
SPLIT="${SUPERGATE_SPLIT:--0.34}"; REACH="${SUPERGATE_REACH:--0.92,0.64}"
PY="${SUPERGATE_PYTHON:-$REPO/.venv/bin/python}"
TREE="$PKG/logs/supergate/tree"; SG="$TREE/a3_deploy/a3_deploy_example/scripts/supergate"
READY="$PKG/logs/supergate/ready_stand.npz"
for f in "$BUNDLE/exported/policy.onnx" "$BUNDLE/params/deploy.yaml" "$TREE/build/native_batch.so" "$READY"; do
  [ -f "$f" ] || { echo "missing: $f" >&2; exit 2; }
done
if [ -d "$SUITE" ]; then DATA="$(realpath "$SUITE")"; else DATA="$SG/data/$SUITE"; fi
[ -d "$DATA" ] || { echo "no such suite: $SUITE" >&2; exit 2; }
SHA="$(sha256sum "$BUNDLE/exported/policy.onnx" | cut -c1-8)"
OUT="$(realpath -m "${4:-$PKG/logs/supergate/scores/$(basename "$DATA")_$SHA}")"
[ ! -e "$OUT" ] || { echo "refusing to overwrite $OUT" >&2; exit 2; }
mkdir -p "$(dirname "$OUT")"

export SUPERGATE_HOME_X="-0.58" SUPERGATE_FH_BAND="${REACH%,*},$SPLIT" SUPERGATE_BH_BAND="$SPLIT,${REACH#*,}"
if [ "${SUPERGATE_HAND:-gripper}" = "bare" ]; then unset SUPERGATE_LEFT_HAND; else export SUPERGATE_LEFT_HAND="0.847,0.1128"; fi
cmd=("$PY" "$SG/run.py" --library "$TREE/build/native_batch.so"
  --model-xml "$REPO/a3_deploy/A3_MuJoCo_Sim/aimrt_mujoco_sim/src/models/bin/cfg/model/a3_pingpong/a3_pingpong.xml"
  --ready-state "$READY" --policy "policy=$BUNDLE" --dataset "$DATA" --output "$OUT" --threads "$THREADS")
if [ ! -r /opt/ros/jazzy/setup.bash ] && [ -z "${CONTAINER_ID:-}" ] && command -v distrobox >/dev/null; then
  cmd=(distrobox enter hope -- env SUPERGATE_HOME_X="$SUPERGATE_HOME_X" SUPERGATE_FH_BAND="$SUPERGATE_FH_BAND"
    SUPERGATE_BH_BAND="$SUPERGATE_BH_BAND" ${SUPERGATE_LEFT_HAND:+SUPERGATE_LEFT_HAND="$SUPERGATE_LEFT_HAND"} "${cmd[@]}")
fi
cd "$REPO"
"${cmd[@]}" > "$OUT.log" 2>&1 || { echo "Supergate failed; see $OUT.log" >&2; tail -5 "$OUT.log" >&2; exit 3; }
python3 "$HERE/report.py" "$OUT" --dataset "$DATA"
