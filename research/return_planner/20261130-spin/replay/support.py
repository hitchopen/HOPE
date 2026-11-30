from pathlib import Path
import csv, io, subprocess
import numpy as np
D=Path(__file__).resolve().parent
def read(path):
    with open(path,newline='') as stream:return list(csv.DictReader(stream))
def write(name,rows):
    with (D/name).open('w',newline='') as out:
        table=csv.DictWriter(out,list(dict.fromkeys(k for r in rows for k in r)))
        table.writeheader();table.writerows(rows)
class Scorer:
    @staticmethod
    def ret(params,mode,requests):
        stream=io.StringIO()
        np.savetxt(stream,np.array(params)[None],fmt='%.11g')
        np.savetxt(stream,np.array([[i,*p,*ref,sec,scale,logged,*cmd] for i,(p,ref,sec,scale,logged,cmd) in enumerate(requests)]),fmt='%.12g')
        out=subprocess.run([D/'native_eval',D/'config/return_physics.yaml',D/'config/ball_physics.json',mode],input=stream.getvalue(),capture_output=True,text=True,check=True)
        return np.loadtxt(io.StringIO(out.stdout),ndmin=2)

TAU=2*np.pi
def direction(w,v):
    if not np.isfinite(w).all():return 'unknown','unknown'
    u=v.copy();u[2]=0;u/=np.linalg.norm(u);coef=np.array([w@np.cross([0,0,1],u),w[2],w@u])/TAU
    i=np.argmax(abs(coef));sg=int(coef[i]<0);speed=np.linalg.norm(coef)
    return [['top','back'],['side+','side-'],['axial+','axial-']][i][sg],('low' if speed<3 else 'medium' if speed<7 else 'high')

def target_metrics(e,o):
    e['command_valid']=int(o[1]);e['return_valid']=int(o[3] and o[1]);e['clear']=int(o[4] and o[1]);good=e['return_valid']
    if good:e['landing_cm']=100*np.linalg.norm(o[5:7]-[2.055,-.7625]);e['dx_cm']=100*(o[5]-2.055);e['dy_cm']=100*(o[6]+.7625)
    e['hit10']=int(e['clear'] and e.get('landing_cm',1e4)<=10)
    e['joint10']=int(e['hit10'] and e['yz_cm']<=8 and e['dt_ms']<=50)
    if o[1] and o[2]:
        v=o[8:11];ref=o[11:14];e['racket_delta_mps']=np.linalg.norm(v-ref);e['normal_delta_deg']=np.degrees(np.arccos(np.clip(v@ref/max(1e-9,np.linalg.norm(v)*np.linalg.norm(ref)),-1,1)))

ev=Scorer()
ev.direction=direction
ev.target_metrics=target_metrics
