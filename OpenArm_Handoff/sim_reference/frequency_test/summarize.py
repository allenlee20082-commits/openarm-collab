"""Measure position increments in the mock controller output, not motor velocity."""
import csv
import math
from pathlib import Path
import subprocess
import sys
import tempfile
from xml.etree import ElementTree as ET
import numpy as np

BASE = Path(__file__).resolve().parent
LOG = BASE.parent / 'motion_logs/20261222_232637_630020_real/controller.csv'
STEP = np.rad2deg(25 / 65535)


def encoded_steps(tool, q):
    hw = ET.parse(BASE.parent / 'arm_only_config/real.urdf').find(
        "ros2_control[@name='openarm_right_hardware_interface']/hardware")
    gains = [float(hw.findtext(f"param[@name='{k}4']")) for k in ('kp','kd')]
    raw = subprocess.check_output([str(tool)], text=True,
                                  input='\n'.join(map(str, [*gains, *q])))
    codes = np.fromstring(raw, sep=' ', dtype=int)
    if codes.shape != q.shape or max(abs((codes*STEP-np.rad2deg(12.5))-q))>1.01*STEP:
        raise ValueError("Check installed OpenArm MIT position format")
    return np.diff(codes)


def code_stats(steps):
    return dict(j4_mit_hold_pct=round(np.mean(steps==0)*100,2),
                j4_mit_steps_ge2=int(np.sum(abs(steps)>=2)),
                j4_mit_max_step_deg=round(max(abs(steps))*STEP,7))


def compare_recording(folder, tool):
    with LOG.open() as f:
        real = np.array([float(r['output_deg']) for r in csv.DictReader(f)
                         if r['side']=='right' and r['joint']=='4'])
    mock = np.loadtxt(folder/'mock_50.csv',delimiter=',',skiprows=1,usecols=4)
    changes = lambda a: np.flatnonzero(abs(np.diff(a))>1e-10)+1
    changed = changes(real)
    # Exclude transition from old command (zero) to actual start pose.
    # Match only the ordered non-repeated outputs. ROS timing differs between runs.
    np.testing.assert_allclose(real[changed],mock[changes(mock)],rtol=0,atol=1e-8)
    active = real[changed[0]:changed[-1]+1]
    print('Recorded J4, matched',len(changed),'distinct successive outputs at 50 Hz.')
    print('Offline MIT encoding of recorded outputs:',code_stats(encoded_steps(tool,active)))


def assess(path,tool):
    rows = np.loadtxt(path,delimiter=',',skiprows=1)
    hz = int(path.stem.split('_')[1])
    q = rows[:,4]  # J4 is the limiting joint of this right-arm path.
    t = (rows[:,0]-rows[0,0])/1e9
    changed = np.flatnonzero(abs(np.diff(q))>1e-10)
    first,last = changed[0],changed[-1]+1
    t,q = t[first:last+1]-t[first],q[first:last+1]
    dt = np.diff(t)
    if np.min(dt)<=0 or np.max(dt)>.015 or abs(t[-1]-17.6)>.05:
        raise ValueError(f'{path}: incomplete controller trace, time step range {min(dt)}..{max(dt)}')
    dq = np.diff(q)
    if abs(q[0]-.36063949)>.0001 or abs(q[-1]-17.167641)>.0001 or min(dq)<-1e-8:
        raise ValueError(f'{path}: different path')
    # Ideal cubic increment at actual controller timestamps over observed duration.
    # Use increments, not position RMS, to detect command stair steps.
    u=t/t[-1]
    ideal=np.diff(q[0]+(q[-1]-q[0])*(3*u**2-2*u**3))
    rms=np.sqrt(np.mean((dq-ideal)**2))
    result=dict(hz=hz,planned_points=math.ceil(17.600250833614254*hz)+1,
                duration_s=round(t[-1],5),max_dt_ms=round(max(dt)*1000,3),
                j4_hold_pct=round(np.mean(abs(dq)<1e-10)*100,2),
                j4_p99_step_deg=round(np.percentile(dq,99),7),j4_max_step_deg=round(max(dq),7),
                j4_step_residual_rms_deg=round(rms,7))
    codes = encoded_steps(tool,q)
    result.update(code_stats(codes))
    result['j4_mit_step_residual_rms_deg']=round(np.sqrt(np.mean((codes*STEP-ideal)**2)),7)
    return result,t,dq,ideal,codes


def main(folder):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt
    with tempfile.TemporaryDirectory() as tmp:
        tool=Path(tmp)/'j4_codes'
        subprocess.run(['g++','-std=c++17',str(BASE/'j4_codes.cpp'),'-lopenarm_can','-o',str(tool)],check=True)
        experiments=[assess(folder/f'mock_{rate}.csv',tool) for rate in (50,75,100,200)]
        compare_recording(folder,tool)
    with (folder/'summary.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=experiments[0][0].keys())
        w.writeheader()
        w.writerows(x[0] for x in experiments)
    fig,axs=plt.subplots(len(experiments),2,figsize=(12,8),sharex=True,sharey='col',squeeze=False)
    fig.subplots_adjust(left=.125,right=.965,top=.795,bottom=.13,hspace=.21,wspace=.16)
    fig.text(.047,.927,'OpenArm 2.0   /   Right J4 command increments',fontsize=18,weight='bold',color='#142c49')
    fig.text(.047,.883,'100 Hz controller   /   Target A   /   17.60 s   /   0.4 s excerpt near peak planned speed',fontsize=11)
    axs[0,0].set_title('Mock JTC output (degrees per tick)',pad=12,weight='bold')
    axs[0,1].set_title('Offline MIT position encoding (counts per tick)',pad=12,weight='bold')
    for (ax,enc),(row,t,dq,ideal,codes) in zip(axs,experiments):
        mid=(t[1:]+t[:-1])/2
        ax.plot(mid,dq,drawstyle='steps-mid',lw=1.45,color='#007e80')
        ax.plot(mid,ideal,ls='--',lw=1.5,color='#d5591e')
        ax.set_ylabel(f"{row['hz']} Hz",rotation=0,labelpad=35,weight='bold')
        ax.set_xlim(8.6,9.0)
        ax.set_yticks([0,.015,.03])
        enc.plot(mid,codes,drawstyle='steps-mid',lw=1.45,color='#315399')
        enc.set_yticks([0,1,2])
        enc.set_ylim(-.15,2.15)
        for plot in (ax,enc):
            plot.grid(axis='y',alpha=.22)
            plot.spines[:].set_visible(False)
    for ax in axs[-1]:
        ax.set_xlabel('Time in motion (s)')
    fig.text(.047,.025,'Orange dashes = ideal cubic increments.    1 MIT count = 0.02186 degrees.    No bus transmission or motor dynamics.',fontsize=10)
    fig.savefig(folder/'increments.png',dpi=150)
    plt.close(fig)


if __name__=='__main__':
    main(Path(sys.argv[1]))
