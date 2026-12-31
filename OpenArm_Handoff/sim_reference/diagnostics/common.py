"""Saved experimental data only. ROS right/left labels are not physical identification."""
import os,sys,csv,math,subprocess,io
from pathlib import Path
from xml.etree import ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
HERE=Path(__file__).resolve().parent
S=HERE.parent
D=HERE/'data'
FIG=HERE/'figures'
LOG=S/'motion_logs/20261222_232637_630020_real'
HOLD=S/'motion_logs/20261222_232016_864766_real'
FREQ=S/'frequency_test/20261222_235015'
sys.path.insert(0,str(S))
from check_kinematics import model, Robot
from audit_mit_load import read,setup,static_model
from arm_checks import validate
urdf=S/'arm_only_config/real.urdf'
root=ET.parse(urdf).getroot()
validate(root,'real')
robot=model()
chain,bodies,gains=setup(urdf)
kp,kd=gains
dp=25/65535
deg,rad=np.rad2deg,np.deg2rad
def save(name,rows):
    with (D/name).open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0].keys())
        w.writeheader()
        w.writerows(rows)
def pose(q):
    p,R,J=robot.fk('right',rad(q))
    return p*1000,R,J
def norm(x):
    return np.linalg.norm(x,axis=-1)
def angle(R):
    return deg(Rotation.from_matrix(R).magnitude())
def log(path):
    t,arr=read(path/'controller.csv',['reference_deg','feedback_deg','output_deg'])
    return (t,*np.moveaxis(arr,2,0))
t,ref,fb,out=log(LOG)
idx=np.flatnonzero(abs(np.diff(out[:,3]))>1.e-10)+1
first,last=idx[0],idx[-1]
q0=fb[first-1]
q1=out[last]
T=1.5*max(abs(rad(q1-q0)))/.025
A=np.array([10.,-152.5,266.])
def cubic(tau):
    u=np.clip(np.asarray(tau)/T,0,1)[...,None]
    return q0+(q1-q0)*(3*u**2-2*u**3), (q1-q0)*6*u*(1-u)/T
def coded(q):
    return np.trunc(np.clip((rad(q)+12.5)/25,0,1)*65535).astype(int)
def run_jtc(rate,spl,times,inconsistent=False):
    n=math.ceil(T*rate)
    times=np.asarray(times)
    knots=np.arange(n+1)/n*T
    q,v=cubic(knots)
    if inconsistent: # Synthetic counterexample only, never dispatched.
        q=q[:2].copy();v=v[:2].copy();knots=knots[:2]
        q[:]=0.;v[:]=0.;v[0,3]=deg(.025);v[1,3]=-deg(.025)
    msg=io.StringIO()
    print(len(knots),int(spl),*kp,*kd,file=msg)
    for k,a,b in zip(knots,rad(q),rad(v)): print(int(k*1e9),*a,*b,file=msg)
    for tick in times:print(round(tick*1e9),file=msg)
    val=np.loadtxt(io.StringIO(subprocess.check_output([HERE/'bin/sample'],input=msg.getvalue(),text=True)),ndmin=2)
    assert val.shape==(len(times),29)
    return deg(val[:,1:8]),deg(val[:,8:15]),deg(val[:,15:22]),val[:,22:].astype(int)
if __name__=='__main__':
    print('Start time, finish time, inferred T',t[first],t[last],T)
    print('q0 before',q0,'initial',fb[0],'goal',q1)
    print('first 3 ref out',ref[first:first+3,3],out[first:first+3,3])
    print('first changed step',out[first]-out[first-1])
    h=log(HOLD)
    print('hold',h[1][-1],h[2][-1],pose(h[1][-1])[0],pose(h[2][-1])[0])
    print('real sample count',len(t),np.percentile(np.diff(t)*1e3,[0,50,99,100]))
    for rate in (50,100):
        r,o,v,c=run_jtc(rate,False,t[first:last+1]-t[first])
        print(rate,abs(o-out[first:last+1]).max(),abs(r-ref[first:last+1]).max(),r[:3,3],o[:3,3])
