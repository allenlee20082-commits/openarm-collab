"""Offline R1-D audit. Input: review_pair result for one static zero hold. Never opens ROS or CAN."""
import sys,csv,json
from collections import defaultdict
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
here=Path(__file__).resolve().parent
sys.path.insert(0,str(here.parent))
from check_kinematics import model
run=Path(sys.argv[1]).resolve()
ros,=list((run/'ros').glob('*_real'))
wire=run/'wire'
meta=json.loads((ros/'session.json').read_text())
info=json.loads((wire/'info.json').read_text())
assert meta['mode']=='real' and not meta['missing'] and not meta['can_error']
assert info['completed'] and not info['manual_stop']
base=meta['start_ns']
a,b=5.,35.
def ts(s):return (int(s)-base)*1e-9
def mask(t):return (t>=a)&(t<b)
def save(name,rows):
    with (run/name).open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def window(arr):
    x=np.asarray(arr)
    assert np.isfinite(x).all() and x[0,0]<a and x[-1,0]>b and (np.diff(x[:,0])>0).all()
    return x[mask(x[:,0])]
def read_ros(name,fields):
    groups=defaultdict(list)
    with (ros/(name+'.csv')).open() as f:
        for r in csv.DictReader(f):
            groups[r['side'],int(r['joint'])].append([ts(r['stamp_ns']),*[float(r[k]) for k in fields]])
    return groups
C=read_ros('controller',['reference_deg','feedback_deg','output_deg'])
J=read_ros('joints',['position_deg','velocity_deg_s','effort_Nm'])
K=read_ros('can',['socket_drops'])
W=defaultdict(list)
with (wire/'decoded.csv').open() as f:
    for r in csv.DictReader(f):
        kind=r['kind']
        if kind=='mit_tx':fields=['q_code','v_code','tau_code','kp_code','kd_code','kp','kd']
        elif kind=='feedback':fields=['q_deg','v_deg_s','tau_Nm','status','t_mos','t_rotor']
        elif kind=='refresh':fields=[]
        else:raise RuntimeError(kind)
        W[r['bus'],int(r['joint']),kind].append([ts(r['kernel_ns']),*[float(r[z]) for z in fields]])
expected={int(s.split()[0]):s.split()[2] for s in (here/'data/codec.txt').read_text().splitlines() if s.split()[1]=='0'}
bytex=defaultdict(list)
with (wire/'raw.csv').open() as f:
    for r in csv.DictReader(f):
        assert int(r['drops'])==0
        if a<=ts(r['kernel_ns'])<b and int(r['msg_flags'])&info['MSG_DONTROUTE']:
            j=int(r['can_id'],0)
            if 1<=j<=7:bytex[r['bus'],j].append(r['hex'])
med=np.median
qstep=np.rad2deg(25/65535)
rows=[];times=[];check=[];pos={};gap={};torque={}
for side,bus in [('right','can0'),('left','can1')]:
    for j in range(1,8):
        key=(side,j)
        ct,ref,fb,out=window(C[key]).T
        jt,q,v,e=window(J[key]).T
        kt,drops=window(K[key]).T
        tx,qp,vp,tp,kp,kd,kpr,kdr=window(W[bus,j,'mit_tx']).T
        rx,rq,rv,re,st,tm,tr=window(W[bus,j,'feedback']).T
        refresh=window(W[bus,j,'refresh'])[:,0]
        assert np.array_equal(rx,kt) and np.max(drops)==0
        assert np.all(out==0) and np.all(ref==0) and np.all(st==1)
        assert len(bytex[bus,j])==len(tx) and all(h==expected[j] for h in bytex[bus,j])
        assert np.all(qp==32767) and np.all(vp==2047) and np.all(tp==2047)
        pos[key]=(jt,q);gap[key]=(rx[1:],1000*np.diff(rx));torque[key]=(jt,e)
        data=np.asarray(W[bus,j,'feedback'])
        ix=np.searchsorted(data[:,0],jt,side='right')-1
        err=np.abs(np.stack([q,v,e],axis=1)-data[ix,1:4])
        eq=lambda i: np.all(np.abs(np.stack([q,v,e],axis=1)-data[ix+i,1:4])<1e-7,axis=1)
        i=np.searchsorted(jt,ct).clip(1,len(jt)-1)
        i-=(abs(jt[i-1]-ct)<abs(jt[i]-ct)).astype(int)
        check.append(dict(side=side,j=j,ros_n=len(jt),max_JTC_JS_skew_ms=1000*max(abs(jt[i]-ct)),
              max_JTC_feedback_JS_deg=max(abs(fb-q[i])),latest_rx_q_equal_pct=100*np.mean(err[:,0]<1e-7),
              max_position_difference_codes=max(err[:,0])/qstep,
              latest_rx_triplet_equal_pct=100*eq(0).mean(),near_triplet_unmatched_count=int((~(eq(-1)|eq(0)|eq(1))).sum()),
              max_previous_RX_age_ms=1000*max(jt-data[ix,0]),rx_stamps_match_other_recorder=True))
        rows.append(dict(side=side,j=j,ref_deg=med(ref),out_deg=med(out),position_med_deg=med(q),position_min_deg=q.min(),
            position_max_deg=q.max(),span_deg=np.ptp(q),error_med_deg=med(fb-ref),error_absmax_deg=max(abs(fb-ref)),
            error_rms_deg=np.sqrt(np.mean((fb-ref)**2)),position_last5_minus_first5_deg=med(q[jt>=30])-med(q[jt<10]),
            v_med_deg_s=med(v),v_mean_deg_s=v.mean(),v_peak_deg_s=max(abs(v)),effort_med_Nm=med(e),effort_span_Nm=np.ptp(e),
            raw_position_span_deg=np.ptp(rq),raw_v_peak_deg_s=max(abs(rv)),TX_packets=len(tx),TX_zero_hex=expected[j],
            q_code=int(qp[0]),v_code=int(vp[0]),tau_code=int(tp[0]),kp_code=int(kp[0]),kd_code=int(kd[0]),
            kp_decoded=kpr[0],kd_decoded=kdr[0],rx_status=int(st[0]),max_mos_code=max(tm),max_rotor_code=max(tr)))
        for name,t in [('MIT_TX',tx),('refresh',refresh),('RX',rx),('JTC',ct),('JS',jt)]:
            dt=np.diff(t)*1000
            times.append(dict(side=side,j=j,stream=name,n=len(t),hz=len(t)/(b-a),min_ms=min(dt),
                mean_ms=dt.mean(),p50_ms=med(dt),p99_ms=np.percentile(dt,99),max_ms=max(dt),
                edge_ms=max(t[0]-a,b-t[-1])*1000,n_ge_300=int(sum(dt>=300))))
save('hold_joints.csv',rows);save('hold_timing.csv',times);save('hold_alignment.csv',check)
print('Full coverage, ordered time, status=1, no drops, independent RX timestamps identical, TX byte matches',sum(x['TX_packets'] for x in rows))
for x in rows:print(x['side'],x['j'],*[round(x[k],5) for k in ['position_med_deg','span_deg','position_last5_minus_first5_deg','v_med_deg_s','v_peak_deg_s','effort_med_Nm','raw_position_span_deg']])
for name in ['MIT_TX','refresh','RX','JTC','JS']:
    subset=[x for x in times if x['stream']==name]
    print(name,'n min/max, dt min/max and max p99',min(x['n'] for x in subset),max(x['n'] for x in subset),*[round(k,5) for k in [min(x['min_ms'] for x in subset),max(x['max_ms'] for x in subset),max(x['p99_ms'] for x in subset)]])
print('Alignment field range')
for k in list(check[0])[2:]:print(k,min(x[k] for x in check),max(x[k] for x in check))
m=model()
for side in ['right','left']:
    t=pos[side,1][0]
    assert all(np.array_equal(t,pos[side,i][0]) for i in range(1,8))
    allq=np.stack([pos[side,i][1] for i in range(1,8)],axis=1)
    q,ix=np.unique(allq,axis=0,return_inverse=True)
    poses=[m.fk(side,np.deg2rad(v)) for v in q]
    p,r=[np.array(z) for z in list(zip(*poses))[:2]]
    p0,r0,_=m.fk(side,np.zeros(7))
    dist=np.linalg.norm(p-p0,axis=1)*1000
    ang=np.rad2deg(Rotation.from_matrix(r@r0.T).magnitude())
    print(side,'zero FK mm',p0*1e3,'hold FK median mm',med(p[ix],axis=0)*1e3,'distance min/median/max mm',np.percentile(dist[ix],[0,50,100]),'angle deg',np.percentile(ang[ix],[0,50,100]))
# A zero-hold experiment only. Separate offset magnitude from variability.
ink='#16344a';teal='#007e77';rust='#bb5029'
plt.rcParams.update({'font.size':10,'text.color':ink,'axes.labelcolor':ink,'xtick.color':ink,'ytick.color':ink,
                     'axes.spines.top':False,'axes.spines.right':False,'axes.spines.left':False,
                     'axes.spines.bottom':False,'axes.axisbelow':True,'grid.alpha':.21})
fig,axs=plt.subplots(2,2,figsize=(12,7.7))
fig.subplots_adjust(top=.81,left=.078,right=.979,bottom=.122,wspace=.19,hspace=.46)
fig.text(.078,.93,'R1-D    /    Zero-position hold',weight='bold',size=20)
fig.text(.078,.881,'30 s common window    •    24 Dec 2026    •    100 Hz JTC    •    42,000 MIT TX and 84,000 motor replies',size=11)
for ax,name,field,unit in zip(axs.flat,['Median position error','Position range within 30 s','Median reported torque','Longest CAN reply interval'],
                              ['error_med_deg','span_deg','effort_med_Nm','gap'],['deg','deg','N m','ms']):
    for side,offset,color in [('right',-.18,teal),('left',.18,rust)]:
        v=[x[field] if field!='gap' else max(gap[(side,x['j'])][1]) for x in rows if x['side']==side]
        ax.bar(np.arange(1,8)+offset,v,width=.34,label='Right / can0' if side=='right' else 'Left / can1',color=color)
    if field in ('error_med_deg','effort_med_Nm'):
        ax.axhline(0,color=ink,lw=.65);ax.set_ylim(-.84,.99)
    if field=='span_deg':
        ax.set_ylim(0,.031);ax.axhline(qstep,color=ink,ls='--',lw=1)
        ax.text(1,.024,'One count = 0.02186 deg',fontsize=9)
    ax.set_xticks(range(1,8),['J'+str(j) for j in range(1,8)])
    ax.set_title(name,loc='left',weight='bold',color=ink,pad=9)
    ax.grid(axis='y');ax.set_ylabel(unit)
fig.legend(*axs[0,0].get_legend_handles_labels(),loc='upper right',bbox_to_anchor=(.985,.98),frameon=False,ncol=2)
fig.text(.079,.035,'Error = feedback minus JTC reference. The reference stayed at zero on all axes. Values use ROS arm labels.',fontsize=10)
fig.savefig(run/'hold_30s.png',dpi=150);plt.close(fig)
