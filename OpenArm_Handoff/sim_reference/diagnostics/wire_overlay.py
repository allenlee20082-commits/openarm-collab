"""Offline timing comparison for decoded MIT and ROS from a single capture. No bus access."""
import sys,csv,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
from audit_mit_load import read

def overlay(ros,wire):
    start=json.loads((ros/'session.json').read_text())['start_ns']
    t,a=read(ros/'controller.csv',['reference_deg','feedback_deg','output_deg'])
    r,f,o=np.moveaxis(a,2,0)
    s,b=read(ros/'joints.csv',['velocity_deg_s','effort_Nm'])
    ids=np.flatnonzero(np.max(np.abs(np.diff(o,axis=0)),axis=1)>1e-8)+1
    lo,hi=(t[ids[0]]-.5,t[ids[-1]]+.5) if len(ids)>1 else (t[0],t[-1])
    streams={}
    with (wire/'decoded.csv').open() as src:
        for row in csv.DictReader(src):
            if row['bus']!='can0' or row['kind'] not in ('mit_tx','feedback') or row['joint'] not in ('1','4','6'): continue
            streams.setdefault((int(row['joint']),row['kind']),[]).append(
                ((int(row['kernel_ns'])-start)*1.e-9,*[float(row[k]) for k in ['q_deg','v_deg_s','tau_Nm']]))
    for j in (4,6,1):
        k=j-1
        x,q,_,_=np.array(streams[j,'mit_tx']).T
        u,y,v,h=np.array(streams[j,'feedback']).T
        if np.any(np.diff(u)<0) or np.any(np.diff(x)<0):raise ValueError('Clock discontinuity')
        select=(s>=lo)&(s<=hi)
        event=s[select][np.argmax(abs(b[select,k,0]))]
        left=max(lo,min(hi-1.4,event-.9))
        spans=[(lo,hi),(left,min(hi,left+1.4))]
        # Only quantify changes in raw position. A stationary code cannot identify frame age.
        last=np.searchsorted(u,t,side='right')-1
        ii=np.flatnonzero((t>=lo)&(t<=hi)&(last>=1))
        ii=ii[y[last[ii]]!=y[last[ii]-1]]
        diff=(f[ii,k]-y[last[ii]])/(np.rad2deg(25/65535))
        print(f'J{j} ROS stamps after a raw change, latest two RX positions distinct: {len(ii)}, '
              f'ROS matches last RX position code: {sum(abs(diff)<.5)}. Not a latency estimate.')
        fig,ax=plt.subplots(4,2,figsize=(14,9),sharex='col',layout='constrained')
        fig.suptitle(f'ROS right J{j}   /   can0 physical side unverified     |     Full window and peak detail',weight='bold')
        for n,(l,m) in enumerate(spans):
            def line(panel,times,z,label,color):
                mask=(times>=l)&(times<=m)
                panel.plot(times[mask],z[mask],label=label,color=color,lw=1.15,drawstyle='steps-post')
            for panel,sets in zip(ax[:,n],[
                [(t,r[:,k],'Reference','#77569f'),(t,o[:,k],'Output','#123853'),(x,q,'MIT local','#038679'),
                 (u,y,'CAN RX','#ba4720'),(t,f[:,k],'ROS feedback','#c38b17')],
                [(u,v,'CAN RX','#ba4720'),(s,b[:,k,0],'ROS','#123853')],
                [(u,h,'CAN RX','#ba4720'),(s,b[:,k,1],'ROS','#123853')],
                [(u[1:],np.diff(u)*1000,'CAN RX','#ba4720'),(x[1:],np.diff(x)*1000,'MIT local','#038679')]]):
                for z in sets:line(panel,*z)
                panel.grid(alpha=.18);panel.set_xlim(l,m)
            ax[-1,n].set_xlabel('Seconds since start of ROS capture')
        for panel,unit in zip(ax[:,0],['Position (deg)','Speed (deg/s)','Effort (Nm)','Interval (ms)']):
            panel.legend(loc='best',ncol=3,fontsize=8);panel.set_ylabel(unit)
        fig.savefig(wire/f'J{j}_overlay.png',dpi=135);plt.close(fig)

if __name__=='__main__':overlay(*map(Path,sys.argv[1:]))
