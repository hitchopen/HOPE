"""Compare saved qualifications with FK residuals at the exact strike state."""
from pathlib import Path
import sys,json,torch,numpy as np
root=Path(sys.argv[1]).resolve();pkg=root/'hope_training/supermimic_hope'
sys.path[:0]=[str(pkg),str(pkg/'tools/supergate')]
import build_questions as bq
torch.set_num_threads(1)
hold=np.load(bq.ASSETS/'stand_backhand.npz')
base=np.r_[hold['body_pos_w'][0,0],hold['body_quat_w'][0,0],np.zeros(6),hold['joint_pos'][0],np.zeros(31)]
rk=bq.Racket(); pref='general_questions_v1_g1234_urdf2_home058_split034'
with np.load(pkg/'assets'/(pref+'.npz')) as z0:
    fam=z0['family']; ok=z0['qualified']
    q0=z0['strike_q'];d0=z0['strike_dq']; errs0=z0['errors']
result={}
for ext in ['','_steady1','_steady1_nearclip_fh','_steady1_nearclip_bh']:
    z=np.load(pkg/'assets'/(pref+ext+'.npz'));ok2=z['qualified'];stored=z['errors'];Q=z['strike_q'];D=z['strike_dq']
    result[ext or 'original']={}
    for f in (0,1):
        sel=(fam==f)&ok2
        ids=np.sort(np.random.default_rng(421+f).choice(np.flatnonzero(sel),4096,replace=False))
        x=np.tile(base,(len(ids),1));x[:,13:44]+=Q[ids];x[:,44:75]=D[ids]
        p,n,v=rk(torch.tensor(x).float(),torch.full((len(ids),),1. if f==0 else -1.))
        V=z['target_velocity'][ids];P=z['target_position_offset'][ids]
        e=np.stack((np.linalg.norm(p.numpy()-P,axis=1),np.rad2deg(np.arccos(np.clip((n.numpy()*V).sum(1)/np.linalg.norm(V,axis=1),-1,1))),np.linalg.norm(v.numpy()-V,axis=1)),axis=1)
        delta=np.abs(e[:,2]-stored[ids,2])
        changed=(abs(D-d0).max(1)>1e-5)&sel
        result[ext or 'original'][str(f)]=dict(n=len(ids),total_qualified=int(sel.sum()),dq_changed_vs_base=int(changed.sum()),
            dq_changed_identical_stored_vel_error=int((changed&(errs0[:,2]==stored[:,2])).sum()),
            reference_velocity_error_disagrees_gt_0p01=int((delta>.01).sum()),vel_error_disagreement_max=float(delta.max()),
            exact_in_default_gate=int((e <= [.03,10,.15]).all(1).sum()), actual_median_p95=np.percentile(e,[50,95],axis=0).tolist(),
            stored_rows_in_default_gate=int((sel&(stored[:,:3] <= [.03,10,.15]).all(1)).sum()))
Path(sys.argv[2]).write_text(json.dumps(result,indent=2))
