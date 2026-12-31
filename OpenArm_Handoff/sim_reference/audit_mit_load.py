"""Offline right-arm MIT hypothesis and static load audit. No ROS or CAN I/O."""
import argparse
import csv
from pathlib import Path
import numpy as np
from check_kinematics import Robot, rotation, vec
from xml.etree import ElementTree as ET

URDF = Path(__file__).with_name('arm_only_config') / 'real.urdf'


def setup(path):
    robot = Robot(path)
    root = ET.fromstring(robot.xml)
    hw = root.find("ros2_control[@name='openarm_right_hardware_interface']/hardware")
    values = {p.get('name'):p.text for p in hw.findall('param')}
    gains = np.array([[float(values[k+str(i)]) for i in range(1,8)] for k in ('kp','kd')])
    bodies = []
    for name in robot.names['right']:
        link = robot.joints[name].find('child').get('link')
        inertial = root.find(f"link[@name='{link}']/inertial")
        bodies.append((float(inertial.find('mass').get('value')),vec(inertial.find('origin').get('xyz'))))
    return robot.chains['right'], bodies, gains


def static_model(chain,bodies,q):
    """dU/dq for each URDF body, world gravity along -Z. Columns are bodies."""
    p, R = np.zeros(3), np.eye(3)
    origins, axes = [], []
    terms = np.zeros((7,7))
    potential = 0.
    for offset, fixed, axis in chain:
        p = p + R @ offset
        R = R @ fixed
        if axis is None:
            continue
        j = len(axes)
        origins.append(p)
        axes.append(R @ axis)
        R = R @ rotation(axis,q[j])
        mass, local = bodies[j]
        center = p + R @ local
        weight = mass * 9.80665
        potential += weight * center[2]
        terms[:j+1,j] = weight * np.cross(axes,center-np.asarray(origins))[:,2]
    return potential, terms


def read(path, fields):
    groups = {}
    with path.open() as f:
        for row in csv.DictReader(f):
            if row['side'] != 'right':
                continue
            sample = groups.setdefault(float(row['time_s']),{})
            sample[int(row['joint'])] = [float(row[k]) for k in fields]
    times = sorted(t for t,g in groups.items() if set(g)==set(range(1,8)))
    if not times:
        raise ValueError(f'No complete right-arm samples in {path}')
    samples = np.array([[groups[t][k] for k in range(1,8)] for t in times])
    return np.array(times), samples


def audit(folder, start, end, urdf):
    chain,bodies,(kp,kd) = setup(urdf)
    t,ctrl = read(folder/'controller.csv',['output_deg','feedback_deg'])
    s,js = read(folder/'joints.csv',['position_deg','velocity_deg_s','effort_Nm'])
    idx = np.searchsorted(s,t).clip(1,len(s)-1)
    idx -= (abs(s[idx-1]-t)<abs(s[idx]-t)).astype(int)
    skew = abs(s[idx]-t)
    mask = (t>=start)&(t<=end)&(skew<=.003)
    mask &= np.isfinite(ctrl).all(axis=(1,2)) & np.isfinite(js[idx]).all(axis=(1,2))
    if not mask.any():
        raise ValueError('No valid samples within 3 ms in the requested interval')
    out,fb = np.moveaxis(ctrl[mask],2,0)
    pos,vel,eff = np.moveaxis(js[idx[mask]],2,0)
    if np.max(abs(fb-pos))>.01:
        raise ValueError('Controller and joint state positions differ by >0.01 deg. Check time alignment.')
    p = kp*np.deg2rad(out-fb)
    d = -kd*np.deg2rad(vel)
    unique, inv = np.unique(fb,axis=0,return_inverse=True)
    parts = np.array([static_model(chain,bodies,q)[1] for q in np.deg2rad(unique)])[inv.reshape(-1)]
    g = parts.sum(axis=2)
    wrist = parts[:,:,6]
    print(f'{mask.sum()} aligned samples, max timestamp skew {1000*max(skew[mask]):.3f} ms')
    print(f'J7 child link mass {bodies[6][0]} kg. Assumptions: upright, dq_cmd=tau_ff=0.')
    print('Medians (Nm). Compare gravity to effort only on static holds.')
    print('  joint      P       D     P+D   effort      G   G_J7body  q_span_deg')
    columns = np.column_stack([np.median(x,axis=0) for x in (p,d,p+d,eff,g,wrist)]+[np.ptp(fb,axis=0)])
    for k,row in enumerate(columns,1):
        print('J%d     '%k+' '.join(f'{x:7.3f}' for x in row))
    return t[mask],out,fb,vel,eff,p,d,g,wrist


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    parser.add_argument('--start',type=float,required=True)
    parser.add_argument('--end',type=float,required=True)
    parser.add_argument('--urdf',type=Path,default=URDF)
    parser.add_argument('--csv',type=Path,help='Optional new output file (will not overwrite)')
    args=parser.parse_args()
    times,*arrays = audit(args.folder,args.start,args.end,args.urdf)
    if args.csv:
        with args.csv.open('x',newline='') as f:
            w=csv.writer(f)
            w.writerow('time_s joint output_deg feedback_deg velocity_deg_s effort_Nm P_Nm D_if_zero_velocity_Nm gravity_model_Nm gravity_J7body_Nm'.split())
            for i,t in enumerate(times):
                for j in range(7):
                    w.writerow([t,j+1,*(arr[i,j] for arr in arrays)])
