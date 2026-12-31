"""Offline summary for one fresh motion_recorder folder. Optional decoded MIT from the same host."""
import argparse,csv,json,sys
from pathlib import Path
import numpy as np
from scipy.signal import find_peaks
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
from check_kinematics import model
from audit_mit_load import read
from decode_mit import V,TAU

def review(folder,wire):
    meta=json.loads((folder/'session.json').read_text())
    if meta['mode']!='real' or meta['missing'] or meta['can_error']:
        raise ValueError('Require complete ROS + CAN real recording')
    t,a=read(folder/'controller.csv',['reference_deg','feedback_deg','output_deg'])
    r,f,o=np.moveaxis(a,2,0)
    s,b=read(folder/'joints.csv',['velocity_deg_s','effort_Nm'])
    v,tau=np.moveaxis(b,2,0)
    if not np.all(np.isfinite(a)) or not np.all(np.isfinite(b)):raise ValueError('Missing or non-finite channels')
    idx=np.where(abs(np.diff(o,axis=0)).max(axis=1)>1e-8)[0]+1
    i,k=(idx[0],idx[-1]) if len(idx)>1 else (0,len(t)-1)
    selected=(s>=t[i])&(s<=t[k])
    if selected.sum()<2:raise ValueError('Not enough overlapping samples')
    print('ROS right only. Output changes:',len(idx),'t(s)',t[i],t[k],'max ROS dt (ms)',max(np.diff(t))*1000)
    print('Analyze one move per capture. Final window includes any residual drift.')
    tm=t>=t[-1]-.5
    ref,R,_=model().fk('right',np.deg2rad(r[-1]))
    final=[model().fk('right',np.deg2rad(y)) for y in f[tm]]
    p,Q=[np.array(z) for z in list(zip(*final))[:2]]
    print('last reference XYZ m',ref,'last measured FK',p[-1])
    print('last 0.5s vs reference max joint deg, mm, rotation deg',abs(f[tm]-r[-1]).max(),
        1000*np.linalg.norm(p-ref,axis=1).max(),np.rad2deg(Rotation.from_matrix(Q@R.T).magnitude()).max())
    if len(idx)>1 and t[-1]-t[k]<.5:print('INCOMPLETE: need more stationary data')
    for j in range(7):
        spd=abs(v[selected,j])
        peaks=find_peaks(spd,height=4,distance=15)[0]
        print('J%d: peak deg/s %.4f events %d max abs error %.4f deg median final Nm %.4f'%(
            j+1,max(spd),len(peaks),abs(f[i:k+1,j]-r[i:k+1,j]).max(),np.median(tau[s>=s[-1]-.5,j])))
    if not wire:return
    groups={}
    with (wire/'decoded.csv').open() as z:
        for row in csv.DictReader(z):
            if row['bus']!='can0' or row['kind'] not in ('mit_tx','feedback'):continue
            groups.setdefault((int(row['joint']),row['kind']),[]).append(
                [(int(row['kernel_ns'])-meta['start_ns'])*1e-9,int(row['q_code'])])
    print('TX nearest JTC stamp within 5 ms. Timing overlap only, does not prove HW consumed individual frames.')
    for j in range(1,8):
        tx=np.array(sorted(groups[j,'mit_tx']));rx=np.array(sorted(groups[j,'feedback']))
        if tx[0,0]>t[i] or tx[-1,0]<t[k] or rx[0,0]>t[i] or rx[-1,0]<t[k]:raise ValueError('Missing clock overlap')
        ptx=tx[(tx[:,0]>=t[i])&(tx[:,0]<=t[k])]
        if len(ptx)<2:raise ValueError('No TX span')
        nearest=np.searchsorted(t,ptx[:,0]).clip(1,len(t)-1)
        nearest-=(abs(t[nearest-1]-ptx[:,0])<abs(t[nearest]-ptx[:,0]))
        good=abs(t[nearest]-ptx[:,0])<.005
        target=np.trunc((np.deg2rad(o[nearest,j-1])+12.5)/25*65535)
        print('J%d: TX repeated %.1f%%, largest count step %g, time matches %d/%d, within 1 code %s'%(
            j,100*np.mean(np.diff(ptx[:,1])==0),max(abs(np.diff(ptx[:,1]))),good.sum(),len(ptx),
            round(100*np.mean(abs(target[good]-ptx[good,1])<=1),3) if any(good) else 'UNKNOWN'))
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('folder',type=Path);p.add_argument('--wire',type=Path)
    a=p.parse_args();review(a.folder,a.wire)
