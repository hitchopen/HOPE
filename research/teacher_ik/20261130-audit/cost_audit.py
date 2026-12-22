"""One-variable ablation of the first-stage regularizer in build_questions.solve."""
from pathlib import Path
import numpy as np, sys, json, torch
root=Path(sys.argv[1]).resolve();pkg=root/'hope_training/supermimic_hope'
sys.path[:0]=[str(pkg),str(pkg/'tools/supergate')]
import build_questions as bq
torch.set_num_threads(1)
z=np.load(pkg/'assets/general_questions_v1_g1234_urdf2_home058_split034_steady1.npz')
f=z['family']; kept=z['qualified']; ids=np.random.default_rng(113).choice(np.flatnonzero((f==1)&kept),128,replace=False)
pos=z['target_position_offset'][ids];vel=z['target_velocity'][ids]
clip=np.load(bq.ASSETS/'stand_backhand.npz');cols=list(bq.WAIST+bq.ARM)
teacher=clip['joint_pos'][60,cols];hold=clip['joint_pos'][0,cols]
cost2=list(bq.COST);cost2[5]=4.
results=[bq.solve(pos,vel,f[ids],cost=cost) for cost in (bq.COST,cost2)]
valid=[(r[:,0]<=.03)&(r[:,1]<=10)&(r[:,2]<=.15) for q,dq,r in results]
common=valid[0]&valid[1]
out={'seed':113,'ids':ids.tolist(),'common_n':int(common.sum()),'cols':cols,'rows':len(ids),'settings':[]}
for (q,dq,err),ok,cost in zip(results,valid,(bq.COST,cost2)):
    d=abs(q[common][:,cols]+hold-teacher)
    out['settings'].append(dict(cost=cost,pass_n=int(ok.sum()),dev_q50_q95=np.percentile(d,[50,95],axis=0).tolist(),
        error_q95=np.percentile(err[common,:3],95,axis=0).tolist()))
Path(sys.argv[2]).write_text(json.dumps(out,indent=2))
