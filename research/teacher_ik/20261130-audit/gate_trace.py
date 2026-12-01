"""Audit already recorded Gate3 runs. Usage: python gate_trace.py repo out.json label=run-dir ..."""
import sys,json,hashlib
from pathlib import Path
root=Path(sys.argv[1]);sys.path.insert(0,str(root/'hope_training/supermimic_hope/tools/gate3'))
import limits
out={}
for arg in sys.argv[3:]:
    label,raw=arg.split('=',1); folder=Path(raw)
    run=json.loads((folder/'run.json').read_text())
    plant=json.loads((folder/'pp_mujoco_plant_report.json').read_text())
    rally=json.loads((folder/'pp_rally_report.json').read_text())
    receipt=json.loads((folder/'pp_gate3_launch_receipt.json').read_text())
    parts=limits.analyse(folder)
    ids={n:hashlib.sha256((folder/n).read_bytes()).hexdigest() for n in ['run.json','pp_runner_trace.csv','pp_mujoco_plant.csv']}
    out[label]=dict(policy=run['policy_sha256'],status=run['status'],scope=run['evidence_scope'],files=ids,
                    motions=parts,collision=plant['collision_ledger'],actual_q_live_termination_faults=rally['actual_q_live_termination_faults'],
                    scenario=receipt['scenario_id'],expected_flights=receipt['expected_flights'])
Path(sys.argv[2]).write_text(json.dumps(out,indent=2))
