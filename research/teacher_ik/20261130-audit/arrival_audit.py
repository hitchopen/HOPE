"""Local ballistic time-shift probe against the versioned racket collision mesh (1 ms)."""
from pathlib import Path
import json,sys
import numpy as np
import torch,mujoco
root=Path(sys.argv[1]).resolve();pkg=root/'hope_training/supermimic_hope';sys.path[:0]=[str(pkg),str(pkg/'tools/supergate')]
from supermimic_hope import a3
import build_questions as bq
from supermimic_hope.core.task import TaskCfg, FourStrokeTask
torch.set_num_threads(1)
ids_source=json.loads(Path(sys.argv[2]).read_text());out={}
meshmodel=mujoco.MjModel.from_xml_path(str(a3.GATE3_XML));md=mujoco.MjData(meshmodel)
ball=meshmodel.geom('gate3_ball_collision').id;facegeom=meshmodel.geom('right_racket_collision').id
bj=meshmodel.body_jntadr[meshmodel.geom_bodyid[ball]];ba=meshmodel.jnt_qposadr[bj]; site=meshmodel.site('right_racket').id
qa=np.array([meshmodel.jnt_qposadr[meshmodel.joint(n).id] for n in a3.JOINTS])
hold=np.load(bq.ASSETS/'stand_backhand.npz');base=np.r_[hold['body_pos_w'][0,0],hold['body_quat_w'][0,0],np.zeros(6),hold['joint_pos'][0],np.zeros(31)]
T=lambda x:torch.as_tensor(x,dtype=torch.float32)
prefix='general_questions_v1_g1234_urdf2_home058_split034'
for f,hand in enumerate(['fh','bh']):
    ids=np.array(ids_source['families'][hand]['ids']);n=len(ids);dest={};out[hand]=dest
    for ext,cr in [('_steady1',0),('_steady1_nearclip_'+hand,0),('_steady1_straight',.04)]:
        z=np.load(pkg/'assets'/(prefix+ext+'.npz'));task=object.__new__(FourStrokeTask);task.cfg=TaskCfg()
        task.cfg.extra_cruise_s=(cr,cr);row=torch.arange(n);task.extra=row;task.family=torch.full((n,),f)
        task.notice=torch.full((n,),.30);task.hold_ref=T(base);task.soft_lo=T(a3.QDES_LO);task.soft_hi=T(a3.QDES_HI)
        task.extra_q=T(z['strike_q'][ids]);task.extra_dq=T(z['strike_dq'][ids]);task.extra_ddq=T(z['strike_ddq'][ids]) if cr else None
        task.extra_front=task._front_load(task.extra_q)
        pos=z['target_position_offset'][ids];vin=z['incoming_velocity'][ids];vgoal=z['target_velocity'][ids];normal=vgoal/np.linalg.norm(vgoal,axis=1,keepdims=True)
        t=np.arange(-100,101)*.001
        states=np.stack([task._direct(row,torch.full((n,),float(-u))).numpy() for u in t],1)
        # Compute site trajectories once; differences use the path after joint clamping.
        point=np.zeros((n,len(t),3));N=point.copy()
        for i in range(n):
            md.qpos[:7]=base[:7]
            for k in range(len(t)):
                md.qpos[qa]=states[i,k,13:44];mujoco.mj_kinematics(meshmodel,md)
                point[i,k]=md.site_xpos[site];N[i,k]=md.site_xmat[site].reshape(3,3)[:,1]*(1-2*f)
        v=np.gradient(point,.001,axis=1); result={}
        possible={}
        for shift in [-40,-20,0,20,40]:
            u=t-shift*.001
            B=pos[:,None]+u[None,:,None]*vin[:,None]+(u*u)[None,:,None]*np.array([0,0,-4.905])
            near=np.linalg.norm(B-point,axis=-1)<.15
            hit=np.zeros(n,bool);quality=hit.copy();de=[];ve=[]
            for i in range(n):
                for k in np.where(near[i])[0]:
                    md.qpos[qa]=states[i,k,13:44];md.qpos[ba:ba+3]=B[i,k];mujoco.mj_kinematics(meshmodel,md)
                    if mujoco.mj_geomDistance(meshmodel,md,ball,facegeom,.20,None)<=0:
                        hit[i]=True
                        angle=np.rad2deg(np.arccos(np.clip(normal[i]@N[i,k],-1,1)));err=np.linalg.norm(v[i,k]-vgoal[i])
                        intended=(B[i,k]-point[i,k])@N[i,k]>0
                        quality[i]=intended and angle<=10 and err<=.30
                        de.append(angle);ve.append(err);break
            possible[shift]=quality
            result[str(shift)]={'mesh_overlap':int(hit.sum()),'intended_face_with_velocity_and_angle':int(quality.sum()),
                'median_face_deg_at_first_touch':float(np.median(de)) if de else None,'median_v_error_mps_at_first_touch':float(np.median(ve)) if ve else None}
        result['all_three_-20_0_20']=int(np.logical_and.reduce([possible[x] for x in (-20,0,20)]).sum())
        dest[ext]=result
        print(hand,ext,result['all_three_-20_0_20'],flush=True)
Path(sys.argv[3]).write_text(json.dumps(out,indent=2))
