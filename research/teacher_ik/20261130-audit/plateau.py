"""Check for a joint held at a soft bound for three samples with a nonzero velocity label."""
from pathlib import Path
import sys,json
import numpy as np,torch
root=Path(sys.argv[1]).resolve();pkg=root/'hope_training/supermimic_hope';sys.path[:0]=[str(pkg),str(pkg/'tools/supergate')]
from supermimic_hope.core.task import TaskCfg, FourStrokeTask
from supermimic_hope import a3
import build_questions as bq
torch.set_num_threads(1)
source=json.loads(Path(sys.argv[2]).read_text());out={}
hold=np.load(bq.ASSETS/'stand_backhand.npz')
base=np.r_[hold['body_pos_w'][0,0],hold['body_quat_w'][0,0],np.zeros(6),hold['joint_pos'][0],np.zeros(31)]
T=lambda x:torch.as_tensor(x,dtype=torch.float32)
for f,h in enumerate(('fh','bh')):
 rows=np.array(source['families'][h]['ids']);n=len(rows);r=torch.arange(n);out[h]={}
 for k,s,cr in [('cubic','_steady1',0),('cruise','_steady1_straight',.04)]:
    z=np.load(pkg/'assets'/('general_questions_v1_g1234_urdf2_home058_split034'+s+'.npz'));m=object.__new__(FourStrokeTask)
    m.cfg=TaskCfg();m.cfg.extra_cruise_s=(cr,cr);m.extra=r;m.family=torch.full((n,),f);m.notice=torch.full((n,),.30)
    m.hold_ref=T(base);m.soft_lo=T(a3.QDES_LO);m.soft_hi=T(a3.QDES_HI);m.extra_q=T(z['strike_q'][rows]);m.extra_dq=T(z['strike_dq'][rows])
    m.extra_ddq=T(z['strike_ddq'][rows]) if cr else None;m.extra_front=m._front_load(m.extra_q)
    S=np.stack([m._direct(r,torch.full((n,),float(-u))).numpy() for u in np.arange(-60,121)*.005],1)
    q=S[:,:,13:44];mid=q[:,1:-1]
    flat=(abs(mid-q[:,2:])<1e-7)&(abs(mid-q[:,:-2])<1e-7)
    limit=(abs(mid-a3.QDES_LO)<5e-7)|(abs(mid-a3.QDES_HI)<5e-7)
    rate=abs(S[:,1:-1,44:]);bad=flat&limit&(rate>.30)
    out[h][k]=dict(count=int(bad.any((1,2)).sum()),n=n,max_label_rad_s=float(np.where(bad,rate,0).max()),per_joint=bad.any(1).sum(0).tolist())
Path(sys.argv[3]).write_text(json.dumps(out,indent=2))
