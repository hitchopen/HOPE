"""Run with Python and NumPy. Usage: python bank_audit.py /path/to/nohope out.json"""
import json, sys, hashlib
from pathlib import Path
import numpy as np
root=Path(sys.argv[1]); out=Path(sys.argv[2])
assets=root/'hope_training/supermimic_hope/assets'
clips=root/'hope_training/whole_body_tracking/assets/wide_stroke_v26_urdf2_plane058_20261110'
stem='general_questions_v1_g1234_urdf2_home058_split034'
names=['stand_forehand','stand_backhand','step_forehand','step_backhand']
cols=[2,5,8,13,18,22,24,26,28,30]
teacher=[np.load(clips/(n+'.npz')) for n in names]
hold=teacher[1]['joint_pos'][0,cols]
def load(s):
    z=np.load(assets/(stem+s+'.npz'),allow_pickle=False)
    return {k:z[k] for k in ('family','qualified','target_position_offset','target_velocity','time_to_strike','strike_q','strike_dq','errors')}
def paired(before,after):
    for k in ('family','target_position_offset','target_velocity','time_to_strike'):
        assert np.array_equal(before[k],after[k])
def quant(x):
    return np.round(np.percentile(x,[50,90,95],axis=0),4).tolist()
def info(z,rows,f):
    q=z['strike_q'][rows][:,cols]+hold
    dq=z['strike_dq'][rows][:,cols]
    d=q-teacher[f]['joint_pos'][60,cols]
    share=np.abs(d) / np.maximum(np.abs(d).sum(1)[:,None],1e-8)
    sp=np.abs(dq) / np.maximum(np.abs(dq).sum(1)[:,None],1e-8)
    return dict(n=len(q),err_p_nv=quant(z['errors'][rows,:3]),abs_deviation_rad=quant(abs(d)),
                signed_deviation_rad=quant(d),signed_joint_speed=quant(dq),
                abs_speed=quant(abs(dq)),top1_abs_deviation_share=quant(share.max(1)),
                top1_abs_speed_share=quant(sp.max(1)),shoulder_yaw_deviation_above_0p6_fraction=float((abs(d[:,5])>0.6).mean()))
a=load('_steady1')
result={'cols':cols,'quantiles':[50,90,95],'rows':len(a['family']),'family':{}}
for f,n in enumerate(names):
    ids=a['family']==f
    result['family'][n]={'total':int(ids.sum()),'steady_qualified':int((ids&a['qualified']).sum()),'teacher_velocity':teacher[f]['joint_vel'][60,cols].tolist(),
                           'steady':info(a,ids&a['qualified'],f)}
for s,fs in [('_steady1_nearclip_fh',[0]),('_steady1_nearclip_bh',[1]),('',[0,1,2,3])]:
    b=load(s);paired(a,b)
    for f in fs:
        group=a['family']==f
        rows=group&a['qualified']&b['qualified']
        result['family'][names[f]][s or 'original']=dict(before=info(a,rows,f),after=info(b,rows,f),
            qualified_new=int((group&b['qualified']).sum()),gained=int((group&~a['qualified']&b['qualified']).sum()),
            lost=int((group&a['qualified']&~b['qualified']).sum()),identical_pose=int((rows&(abs(a['strike_q']-b['strike_q']).max(1)<1e-6)).sum()))
    del b
adapter=np.load(clips/'reference_adapter.npz')
result['clip_adapter']={}
rec=json.loads((clips/'reference_adapter.receipt.json').read_text())
result['adapter_hash_checked']=hashlib.sha256((clips/'reference_adapter.npz').read_bytes()).hexdigest()==rec['adapter_sha256']
for f,n in enumerate(names):
    group=adapter['family']==f; rows=group & adapter['qualified']
    d=abs(adapter['delta_q'][rows])
    result['clip_adapter'][n]=dict(total=int(group.sum()),kept=int(rows.sum()),abs_delta_rad=quant(d),at_nominal_correction_bound_fraction=(np.abs(d-np.array([.95,.75,.75,.75,.65,.65,.65]))<1e-4).mean(0).tolist(),top1_abs_delta_share=quant(d.max(1)/np.maximum(d.sum(1),1e-8)))
out.write_text(json.dumps(result,indent=2))
