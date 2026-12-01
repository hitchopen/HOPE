from support import D,read,ev,write
import numpy as np, json
from scipy.optimize import least_squares
from collections import defaultdict
from pathlib import Path
rows=[r for r in read(D/'replay.csv') if r.get('quality')]
vec=lambda prefix:np.array([[float(r[prefix+c]) for c in 'xyz'] for r in rows])
p,v,native,obs,prop,prior,rp,rv,rw=map(vec,['p','v','native','obs','prop','prior','refp','refv','refw'])
split,phase,ids=(np.array([r[k] for r in rows]) for k in ('split','phase','id'))
gate=np.array([r['domain']=='1' for r in rows]);seen=np.array([r['observed']=='1' for r in rows])
bounce=np.array([int(r['bounce']) for r in rows])
lead=np.array([float(r['clock'])-float(r['source']) for r in rows])
trust=np.array([r['quality']=='verified' for r in rows])
along=v.copy();along[:,2]=0.;speed=np.linalg.norm(along,axis=1);along/=speed[:,None]
up=np.tile([0.,0.,1.],(len(v),1));axes=np.stack([along,np.cross(up,along),up],1)
to=lambda w:np.einsum('nij,nj->ni',axes,w)/(2*np.pi)
world=lambda w:np.einsum('nij,ni->nj',axes,w)*(2*np.pi)
prior[~gate]=native[~gate];a,o,pr,y=map(to,[prior,obs,prop,rw]);pred=a.copy();params={}
for b in [0,1]:
 for k in range(3):
    train=(split=='train')&(bounce==b)&seen&gate
    X=np.stack([a[:,k],o[:,k],pr[:,k]-o[:,k],speed if k==1 else np.zeros(len(v))],1)
    anchor=np.array([1.,0.,0.,0.]);data=X[train];labels=y[train,k];_,ii,num=np.unique(ids[train],return_inverse=True,return_counts=True)
    weight=(.45+.55*trust[train])/num[ii];weight=np.sqrt(weight/weight.mean())
    c=least_squares(lambda x:np.r_[weight*(data@x-labels),4*(x-anchor)],anchor,loss='soft_l1',f_scale=1.5,bounds=(-2,2)).x
    use=(bounce==b)&seen&gate;pred[use,k]=X[use]@c;params[f'{b}{k}']=list(c)
tests={}
for dims in ('transverse','horizontal','all'):
 for time in ('all','middle'):
    for fraction in (.5,1.):
      mask=np.array({'all':[1.,1.,1.],'horizontal':[1.,1.,0.],'transverse':[0.,1.,0.]}[dims])
      # Fixed continuous shoulder, zero extra correction for terminal/earliest packets.
      weight=np.clip((lead-.07)/.08,0,1)*np.clip((.40-lead)/.12,0,1) if time=='middle' else np.ones(len(v))
      tests[f'{dims}-{time}-{fraction}']=world(a+fraction*weight[:,None]*mask*np.clip(pred-a,-18,18))
tests['prior']=prior;tests['native']=native
def evaluate(w,indices):
 q=ev.ret([.759,-.0441],'nominal',[(np.r_[p[i],v[i],w[i]],np.r_[rp[i],rv[i],rw[i]],float(rows[i]['sec']),float(rows[i]['scale']),0,[0,0,0]) for i in indices])
 results=[]
 for i,z in zip(indices,q):
    r=rows[i];rec={k:r[k] for k in ['session','id','take','split','phase','revision','adopted','quality','scale','domain','observed']}
    direction,size=ev.direction(rw[i],rv[i]);rec.update(direction=direction,size=size,dt_ms=float(r['dt_ms'] or 'nan'),yz_cm=float(r['yz_cm'] or 'nan'),side_abs_rps=abs(w[i,2]-rw[i,2])/(2*np.pi),side_opposite=int(w[i,2]*rw[i,2]<0),side_ref_rps=rw[i,2]/(2*np.pi))
    ev.target_metrics(rec,z);rec.update(zip(['cmdx','cmdy','cmdz'],z[8:11]));results.append(rec)
 return results
def score(records):
    d=np.array([r.get('landing_cm',300) for r in records]);return {'n':len(d),'median_cm':float(np.median(d)),'p90_cm':float(np.percentile(d,90)),'hit10':sum(r['hit10'] for r in records),'clear':sum(r['clear'] for r in records),'joint10':sum(r['joint10'] for r in records),'side_abs_rps':float(np.median([r['side_abs_rps'] for r in records]))}
val=[];loss={}
grid={k:w for k,w in tests.items() if k!='native'}
for name,w in grid.items():
 records=evaluate(w,np.flatnonzero(split=='val'));loss[name]=0.
 for stage,wt in [('first',.4),('200',.4),('100',.1),('40',.1)]:
    s=score([r for r in records if r['phase']==stage]);val.append(dict(method=name,phase=stage,**s));loss[name]+=wt*(s['median_cm']+.15*s['p90_cm']-10*s['hit10']/s['n'])
winner=min(loss,key=loss.get);write('validation.csv',val);(D/'params.json').write_text(json.dumps(dict(winner=winner,coefficients=params,validation_loss=loss),indent=2))
scored=[];totals=[];byspin=[]
for name,w in [('installed',native),('prior',prior),('final',tests[winner])]:
 records=evaluate(w,np.arange(len(rows)))
 for r in records:r['method']=name
 scored+=records;groups=defaultdict(list);sub=defaultdict(list)
 for r in records:
    groups[r['split'],r['phase']].append(r)
    if r['adopted']=='1':groups[r['split'],'last_adopted'].append(r)
    if r['quality']=='verified':groups[r['split'],r['phase']+'_verified'].append(r)
    sub[r['split'],r['phase'],r['direction'],r['size']].append(r)
 for (s,ph),rr in groups.items():totals.append(dict(method=name,split=s,phase=ph,**score(rr)))
 for (s,ph,di,si),rr in sub.items():byspin.append(dict(method=name,split=s,phase=ph,direction=di,size=si,**score(rr)))
write('scores.csv',totals);write('by_spin.csv',byspin);write('per_packet_scores.csv',scored)
print(winner,loss[winner]);print([(r['method'],r['split'],r['phase'],round(r['median_cm'],1),r['hit10'],r['n']) for r in totals if r['split'] in ['test','1130'] and r['phase'] in ['first','200','100','40','last_adopted']])
