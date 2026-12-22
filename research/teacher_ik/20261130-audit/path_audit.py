"""Offline direct-reference replay. Usage: python path_audit.py /path/to/nohope out.json"""
import json,sys
from pathlib import Path
import numpy as np
import torch, mujoco
root=Path(sys.argv[1]).resolve(); out=Path(sys.argv[2])
pkg=root/'hope_training/supermimic_hope'
sys.path[:0]=[str(pkg),str(pkg/'tools/supergate')]
import build_questions as bq
from supermimic_hope.core.task import FourStrokeTask,TaskCfg
from supermimic_hope import a3
torch.set_num_threads(1)
stem='general_questions_v1_g1234_urdf2_home058_split034'
def bank(s): return np.load(pkg/'assets'/(stem+s+'.npz'))
model,_=a3.build_model()
model.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_CONTACT)
data=mujoco.MjData(model)
ix=a3.indices(model); cols=list(bq.WAIST+bq.ARM); dofs=ix['dof'][cols]
effort=np.array([float(model.actuator(a3.JOINTS[j]+'_pd').forcerange[1]) for j in cols])
hold=np.load(bq.ASSETS/'stand_backhand.npz')
base=np.r_[hold['body_pos_w'][0,0],hold['body_quat_w'][0,0],np.zeros(6),hold['joint_pos'][0],np.zeros(31)]
tens=lambda x:torch.as_tensor(x,dtype=torch.float32)
z0,zs,zdd=bank(''),bank('_steady1'),bank('_steady1_straight')
def qt(x): return np.round(np.quantile(x,[.5,.9,.95],axis=0),4).tolist()
def targets(z): return tuple(z[k] for k in ('target_position_offset','target_velocity','family','time_to_strike'))
def unit(x): return x/np.maximum(np.linalg.norm(x,axis=-1,keepdims=True),1e-12)
def angle(x,y): return np.rad2deg(np.arccos(np.clip((unit(x)*unit(y)).sum(-1),-1,1)))
def run(z,ids,f,D,cruise,taper,early=True):
    cfg=TaskCfg(); cfg.extra_cruise_s=(cruise,cruise);cfg.extra_cruise_taper=taper;cfg.extra_cruise_brake=float(taper)
    if not early: cfg.extra_urgent_load=cfg.extra_front_load=0.0
    n=len(ids); rows=torch.arange(n)
    task=object.__new__(FourStrokeTask)
    task.cfg=cfg; task.family=torch.full((n,),f);task.extra=rows
    task.hold_ref=tens(base); task.extra_q=tens(z['strike_q'][ids]);task.extra_dq=tens(z['strike_dq'][ids])
    task.extra_ddq=tens(z['strike_ddq'][ids]) if cruise and 'strike_ddq' in z.files else None
    task.notice=torch.full((n,),D);task.soft_lo=tens(a3.QDES_LO);task.soft_hi=tens(a3.QDES_HI)
    task.extra_front=task._front_load(task.extra_q)
    vel=z['target_velocity'][ids]; pos=z['target_position_offset'][ids]
    t=np.arange(-round(D/.005),121)*.005
    S=np.stack([FourStrokeTask._direct(task,rows,torch.full((n,),float(-u))).numpy() for u in t],1)
    q=S[:,:,13:44].astype(float); dq=np.gradient(q,.005,axis=1,edge_order=2); ddq=np.gradient(dq,.005,axis=1,edge_order=2)
    soft=((q[:,:,cols] <= a3.QDES_LO[cols]+2e-6)|(q[:,:,cols]>=a3.QDES_HI[cols]-2e-6))
    mismatch=(abs(S[:,:,44:][:,:,cols]-dq[:,:,cols])>.3)&soft
    w=np.flatnonzero(abs(t)<=.04001); nwin=len(w); center=np.argmin(abs(t))
    P=np.empty((n,nwin,3)); V=P.copy(); N=P.copy()
    tau=np.zeros((n,len(t),len(cols))); contribution=np.empty((n,len(cols)))
    jp=np.zeros((3,model.nv)); jr=jp.copy(); inertia=np.zeros(model.nv); acc=inertia.copy()
    data.qpos[:7]=base[:7]; s=ix['racket_site']
    for i in range(n):
        for k in range(len(t)):
            data.qpos[ix['qpos']]=q[i,k];data.qvel[ix['dof']]=dq[i,k];acc[ix['dof']]=ddq[i,k]
            mujoco.mj_fwdPosition(model,data);mujoco.mj_fwdVelocity(model,data)
            mujoco.mj_mulM(model,data,inertia,acc)
            tau[i,k]=(inertia[dofs]+data.qfrc_bias[dofs])/effort
            if w[0]<=k<=w[-1]:
                h=k-w[0];mujoco.mj_jacSite(model,data,jp,jr,s)
                P[i,h]=data.site_xpos[s];N[i,h]=data.site_xmat[s].reshape(3,3)[:,1]*(1 if f==0 else -1)
                V[i,h]=jp@data.qvel
                if k==center:
                    c=np.abs((unit(vel[i])@jp[:,dofs])*data.qvel[dofs]);contribution[i]=c/max(c.sum(),1e-12)
    pe=np.linalg.norm(P-pos[:,None,:]-t[w][None,:,None]*vel[:,None,:],axis=-1)
    ve=np.linalg.norm(V-vel[:,None],axis=-1); ne=angle(N,vel[:,None])
    good=(pe<=.03)&(ve<=.30)&(ne<=10)
    pk=np.abs(tau).max(1)
    metrics={'rows':n,'peak_tau_util':qt(pk.max(1)),'peak_tau_util_by_joint':qt(pk),
             'highest_tau_joint_counts':np.bincount(pk.argmax(1),minlength=10).tolist(),
             'any_gt_limit':int((pk.max(1)>1).sum()),'soft_touch_rows':int(soft.any(axis=(1,2)).sum()),
             'soft_touch_with_rate_mismatch_rows':int(mismatch.any(axis=(1,2)).sum()),'peak_ddq_rad_s2':qt(np.abs(ddq[:,:,cols]).max(axis=(1,2))),
             'peak_dq_rad_s':qt(np.abs(dq[:,:,cols]).max(axis=(1,2))),
             'largest_projected_speed_share':qt(contribution.max(1)),'peak_jerk_rad_s3':qt(abs(np.gradient(ddq[:,:,cols],.005,axis=1)).max(axis=(1,2)))}
    for ms in (0,10,20,40):
        use=abs(t[w])<=ms*.001+1e-7
        metrics[str(ms)]={'pass_all':int(good[:,use].all(1).sum()),'max_p_error_m':qt(pe[:,use].max(1)),'max_v_error_mps':qt(ve[:,use].max(1)),'max_face_error_deg':qt(ne[:,use].max(1))}
    use=abs(t[w])<=.020001
    metrics['sensitivity_20ms']={}
    for dv in (.15,.30,.50,1.0):
        for angle_tol in (10,15):
            all_ok=((pe[:,use]<=.03)&(ve[:,use]<=dv)&(ne[:,use]<=angle_tol)).all(1)
            metrics['sensitivity_20ms'][f'{dv:.2f}mps_{angle_tol}deg']=int(all_ok.sum())
    return metrics
res=json.loads(out.read_text()) if out.exists() else {'seed':317,'setting':'nominal reference, dt 5 ms, fixed pelvis, M qdd + bias, 10 upper-body axes','effort_Nm':effort.tolist(),'families':{}}
for f,s in enumerate(['fh','bh']):
    zn=bank('_steady1_nearclip_'+s)
    for zz in [zs,zdd,zn]:
        assert all(np.array_equal(a,b) for a,b in zip(targets(z0),targets(zz)))
    allowed=(z0['family']==f)&z0['qualified']&zs['qualified']&zdd['qualified']&zn['qualified']
    ids=np.sort(np.random.default_rng(317+f).choice(np.flatnonzero(allowed),128,replace=False))
    out_f=res['families'].setdefault(s,{'ids':ids.tolist(),'common_pool':int(allowed.sum())}); assert out_f['ids']==ids.tolist()
    for D in (.30,.40):
        for name,z,cr,ta in [('original_cubic',z0,0,False),('steady_cubic',zs,0,False),('cubic_without_front_warp',zs,0,False),('steady_cruise_no_ddq',zs,.04,False),('nearclip_cubic',zn,0,False),('straight_cruise',zdd,.04,False),('straight_taper',zdd,.04,True)]:
            key=f'{D:.2f}_{name}'
            if key in out_f and 'sensitivity_20ms' in out_f[key]: continue
            out_f[key]=run(z,ids,f,D,cr,ta,early=name!='cubic_without_front_warp')
            out.write_text(json.dumps(res,indent=2))
            print(s,key,out_f[key]['20']['pass_all'],out_f[key]['peak_tau_util'],flush=True)
