"""Replay the recorded-clip adapter at its native clock. Usage: python clip_audit.py NOHOPE out.json"""
import sys,json,hashlib
from pathlib import Path
import torch,numpy as np
root=Path(sys.argv[1]).resolve();pkg=root/'hope_training/supermimic_hope'
sys.path[:0]=[str(pkg),str(pkg/'tools/supergate')]
import build_questions as bq
from supermimic_hope.core.task import FourStrokeTask,TaskCfg,RIGHT_ARM,FAMILIES
from supermimic_hope.core.rotations import quat_to_matrix
torch.set_num_threads(1)
p=bq.ASSETS
rec=json.loads((p/'reference_adapter.receipt.json').read_text())
assert hashlib.sha256((p/'physical_tuple_bank.npz').read_bytes()).hexdigest()==rec['bank_sha256']
bank=np.load(p/'physical_tuple_bank.npz');ad=np.load(p/'reference_adapter.npz')
pos=bank['target_position_offset'];vel=bank['target_velocity']
fam=ad['family'];dq=ad['delta_q'];dv=ad['delta_dq'];qualified=ad['qualified'].astype(bool)
racket=bq.Racket(); t=object.__new__(FourStrokeTask);t.cfg=TaskCfg();t.extra=None
t.T=torch.tensor(t.cfg.minimum_lead);t.L=torch.tensor(t.cfg.complete_lead);t.arm=torch.tensor(RIGHT_ARM)
t.clip=[]
for name in FAMILIES:
    z=np.load(p/f'{name}.npz');quat=torch.tensor(z['body_quat_w'][:,0])
    wb=(quat_to_matrix(quat).transpose(-1,-2)@torch.tensor(z['body_ang_vel_w'][:,0])[...,None])[...,0]
    t.clip.append(torch.cat((torch.tensor(z['body_pos_w'][:,0]),quat,torch.tensor(z['body_lin_vel_w'][:,0]),wb,torch.tensor(z['joint_pos']),torch.tensor(z['joint_vel'])),-1))
t.clip=torch.stack(t.clip).float();t.hold_ref=t.clip[1,0].clone();t.hold_ref[7:13]=0;t.hold_ref[44:]=0
rt,sp,lt=t.cfg.side_bounds; y=pos[:,1]
side=[(y>=rt)&(y<=sp),(y>=sp)&(y<=lt),y<=rt,y>=lt]
notice=np.ceil(np.minimum(bank['time_to_strike'],1.2-1e-5)/.02)*.02
out={}
for f,name in enumerate(FAMILIES):
    pool=np.flatnonzero((fam==f)&qualified&(notice+1e-6>=t.cfg.minimum_lead[f])&side[f])
    ids=np.sort(np.random.default_rng(318+f).choice(pool,1024,replace=False));n=len(ids)
    t.family=torch.full((n,),f);t.row=torch.arange(n);t.hold=torch.zeros(n);sign=torch.full((n,),1. if f%2==0 else -1.)
    P=torch.tensor(pos[ids]).float();V=torch.tensor(vel[ids]).float();N=V/V.norm(dim=1,keepdim=True)
    out[name]={'pool':len(pool),'rows':n}
    for adapted in (False,True):
        t.q_dq=torch.tensor(dq[ids] * int(adapted));t.q_ddq=torch.tensor(dv[ids]*int(adapted))
        errors=[]
        for tick in range(-2,3):
            t.k=torch.full((n,),60+tick);ref,tts,_,_=t._reference()
            point,normal,v=racket(ref,sign)
            errors.append(torch.stack(((point-(P-V*tts[:,None])).norm(dim=1),(v-V).norm(dim=1),
                torch.rad2deg(torch.acos((normal*N).sum(1).clamp(-1,1)))),dim=1).numpy())
        err=np.stack(errors,1); g=(err <= [0.03,.30,10]).all(2)
        dest={}
        for b in (0,1,2):
            sl=slice(2-b,3+b)
            dest[b*20]={'pass_all':int(g[:,sl].all(1).sum()),'p50_max_err_pos_vel_face':np.round(np.median(err[:,sl].max(1),axis=0),4).tolist()}
        out[name]['adapter' if adapted else 'raw_clip']=dest
Path(sys.argv[2]).write_text(json.dumps(out,indent=2))
