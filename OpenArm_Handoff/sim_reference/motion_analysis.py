"""Generate plots from an OpenArm recording without ROS, hardware, or a display."""
import argparse
import csv
from pathlib import Path
import json
import numpy as np

COLUMNS = {
    'controller': ('reference_deg','feedback_deg','error_deg'),
    'joints': ('velocity_deg_s','effort_Nm'),
    'can': ('interval_ms','socket_drops')
}


def read_stream(path, stream, side, start, end):
    keys = ('time_s',) + COLUMNS[stream]
    series = {j: [] for j in range(1,8)}
    file = path / (stream+'.csv')
    if file.exists():
        with file.open(newline='') as f:
            for row in csv.DictReader(f):
                if row['side'] == side and start <= float(row['time_s']) <= end:
                    series[int(row['joint'])].append(tuple(float(row[k]) for k in keys))
    return {j:dict(zip(keys,np.array(rows).reshape(-1,len(keys)).T)) for j,rows in series.items()}


def maximum(values):
    valid = values[np.isfinite(values)]
    return float(np.max(np.abs(valid))) if valid.size else np.nan


def metrics(j, ctrl, js, can):
    e = ctrl['error_deg']
    valid = e[np.isfinite(e)]
    gap = can['interval_ms']
    return dict(joint=j, controller_rows=len(e), joint_state_rows=len(js['time_s']),
                max_abs_error_deg=maximum(e),
                rms_error_deg=float(np.sqrt(np.mean(valid**2))) if valid.size else np.nan,
                max_abs_velocity_deg_s=maximum(js['velocity_deg_s']),
                max_abs_effort_Nm=maximum(js['effort_Nm']),
                can_frames=len(gap), max_interval_ms=maximum(gap[gap>=0]),
                reversed_timestamps=int(np.sum(gap<0)), intervals_ge_300ms=int(np.sum(gap>=300)),
                bus_socket_drops=maximum(can['socket_drops']))


def draw(file, side, j, mode, ctrl, js, can, limits):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.ticker import MaxNLocator

    navy,teal,orange = '#142e49','#007c82','#c85219'
    fig,axes = plt.subplots(5,1,figsize=(12,10),sharex=True)
    fig.subplots_adjust(left=.13,right=.97,bottom=.08,top=.88,hspace=.32)
    fig.text(.045,.949,f'OpenArm 2.0   /   {side.upper()}   /   J{j}',size=20,weight='bold',color=navy)
    fig.text(.045,.916,f'{mode.upper()}     {file.parent.name}     |     Feedback minus reference     |     Raw samples',size=10,color='#445d76')
    panels = [
        ('Angle\n(deg)',ctrl,'feedback_deg',teal),
        ('Velocity\n(deg/s)',js,'velocity_deg_s',navy),
        ('Error\n(deg)',ctrl,'error_deg',orange),
        ('Effort\n(N m)',js,'effort_Nm',navy),
        ('CAN gap\n(ms)',can,'interval_ms',teal),
    ]
    for ax,(label,src,key,color) in zip(axes,panels):
        ax.set_ylabel(label,rotation=0,ha='right',va='center',labelpad=16,color=navy,weight='bold')
        ax.grid(color='#dce5ed',linewidth=.7)
        ax.set_axisbelow(True)
        ax.spines[:].set_visible(False)
        ax.tick_params(length=0,pad=6,labelsize=9,colors=navy)
        ax.yaxis.set_major_locator(MaxNLocator(nbins=4))
        ax.ticklabel_format(useOffset=False,axis='y')
        if not np.isfinite(src[key]).any():
            ax.text(.5,.5,'No CAN on Mock Hardware' if mode=='mock' and key=='interval_ms'
                    else 'No recorded values',transform=ax.transAxes,ha='center',color='#526476')
            ax.set_yticks([])
            continue
        t,y = src['time_s'],src[key]
        if key=='interval_ms':
            ax.scatter(t,y,s=3,color=color,alpha=.6,linewidths=0)
            bad = (y>=300)|(y<0)
            ax.scatter(t[bad],y[bad],s=20,color=orange)
        else:
            # Do not imply continuity over missing ROS data.
            breaks = np.flatnonzero((np.diff(t)>.05)|(np.diff(t)<=0))+1
            x = np.insert(t,breaks,np.nan)
            ax.plot(x,np.insert(y,breaks,np.nan),lw=1.4,color=color,label='Feedback')
            if key=='feedback_deg':
                ax.step(x,np.insert(ctrl['reference_deg'],breaks,np.nan),where='post',
                        color=orange,ls='--',lw=1.25,label='Reference')
                ax.legend(loc='lower left',bbox_to_anchor=(.62,1.01),frameon=False,ncol=2,fontsize=9)
    axes[-1].set(xlim=limits,xlabel='Time since recording started (s)')
    if mode=='mock':
        fig.text(.13,.018,'Mock velocity and effort may be zero. They do not represent motor measurements.',color=orange,fontsize=9)
    elif np.any(can['socket_drops']>0):
        fig.text(.13,.018,'CAN receive queue dropped frames. Check gaps against a second capture.',color=orange,fontsize=9)
    fig.savefig(file,dpi=130)
    plt.close(fig)


def analyze(path, side, start=0., end=None, joint=None):
    meta = json.loads((path/'session.json').read_text())
    duration = (meta['end_ns']-meta['start_ns'])/1e9
    end = min(end,duration) if end is not None else duration
    if not 0<=start<end:
        raise ValueError(f'Choose a time interval within 0..{duration:.3f} seconds')
    ctrl,js,can = [read_stream(path,s,side,start,end) for s in COLUMNS]
    folder = path if start==0 and end==duration else path/f'window_{start:g}_{end:g}'
    folder.mkdir(exist_ok=True)
    rows = [metrics(j,ctrl[j],js[j],can[j]) for j in ctrl]
    with (folder/f'{side}_summary.csv').open('w',newline='') as f:
        writer = csv.DictWriter(f,fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    for row in rows:
        j = row['joint']
        if meta['mode']=='real' and (row['can_frames']<2 or row['reversed_timestamps']
                or row['intervals_ge_300ms'] or row['bus_socket_drops']):
            print(f'Check {side} J{j} CAN capture. See summary for details.')
        if joint is None or joint==j:
            draw(folder/f'{side}_J{j}.png',side,j,meta['mode'],ctrl[j],js[j],can[j],(start,end))
    print('Plots and summary:',folder)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session', type=Path)
    parser.add_argument('--side',choices=['right','left'],default='right')
    parser.add_argument('--joint',type=int,choices=range(1,8))
    parser.add_argument('--start',type=float,default=0.)
    parser.add_argument('--end',type=float)
    a = parser.parse_args()
    analyze(a.session,a.side,a.start,a.end,a.joint)
