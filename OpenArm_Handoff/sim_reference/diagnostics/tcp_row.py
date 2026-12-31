"""Offline FK row for an externally timed, stationary interval in an existing ROS recording."""
import sys,csv,argparse,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
from check_kinematics import model
from audit_mit_load import read

def prepare(folder,start,end,dest):
    meta=json.loads((folder/'session.json').read_text())
    if meta['mode']!='real' or meta['can_error'] or meta['missing']:
        raise ValueError("Need a complete recorded session")
    t,a=read(folder/'controller.csv',['feedback_deg'])
    z=(t>=start)&(t<=end)
    t=t[z];q=a[z,:,0]
    if len(t)<20 or t[-1]-t[0]<.5 or np.max(np.diff(t))>.05 or t[0]-start>.05 or end-t[-1]>.05:
        raise ValueError("Incomplete window or clock gap")
    if not np.isfinite(q).all() or np.ptp(q,axis=0).max()>.1:
        raise ValueError("Window is not a stationary hold")
    p,R,_=model().fk('right',np.deg2rad(np.median(q,axis=0)))
    xyzrpy=np.r_[1000*p,Rotation.from_matrix(R).as_euler('xyz',degrees=True)]
    header=(Path(__file__).resolve().parent/'data/tcp_template.csv').read_text().strip().split(',')
    with dest.open('x') as f:
        w=csv.writer(f);w.writerow(header)
        w.writerow([f'{folder.name}_{start:g}_{end:g}',*xyzrpy,*['']*6])
    print('ROS right J7 child, median joint angles, mm and deg:',xyzrpy)
    print('Manual entry required for six external pose fields. No TCP offset applied.')
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('folder',type=Path)
    p.add_argument('start',type=float);p.add_argument('end',type=float);p.add_argument('dest',type=Path)
    a=p.parse_args();prepare(a.folder,a.start,a.end,a.dest)
