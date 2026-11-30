#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
repo=$(git -C "$here" rev-parse --show-toplevel)
scratch=$(mktemp -d)
trap 'rm -rf -- "$scratch"' EXIT
cp -r "$here/replay" "$here/validation" "$scratch/"
cd "$scratch/replay"
mkdir -p build
pkg="$repo/hope_ws/src/hope_planner_cpp"
cxx=(g++ -O3 -DNDEBUG -std=c++17 "-I$pkg/include" -I/usr/include/eigen3)
"${cxx[@]}" native_eval.cpp "$pkg/src/racket_target_planner.cpp" "$pkg/src/trajectory_predictor.cpp" -lyaml-cpp -o native_eval
"${cxx[@]}" test_solution.cpp -o build/test_solution
build/test_solution < parity.in > build/parity.out
OPENBLAS_NUM_THREADS=1 python3 fit_solution.py
python3 - <<'PY'
import numpy as np,json,csv
from pathlib import Path
assert np.max(np.abs(np.fromfile('build/parity.out')-np.fromfile('parity.expected'))) < 1e-8
here=json.load(open('params.json'));expected=json.load(open('../validation/params.json'))
assert here['winner']==expected['winner']
for k,v in here['coefficients'].items():np.testing.assert_allclose(v,expected['coefficients'][k],rtol=1e-5,atol=1e-6)
read=lambda p:list(csv.DictReader(open(p)))
left,right=read('scores.csv'),read('../validation/scores.csv');assert len(left)==len(right)
for a,b in zip(left,right):
 for k in ('method','phase','split','hit10','n'):assert a[k]==b[k]
 np.testing.assert_allclose(float(a['median_cm']),float(b['median_cm']),atol=.01)
print('PASS scoring, fitted coefficients, phase results and native inference parity')
PY
