"""Offline start-state, static load and timing checks, optional CSV of external measurements."""
import argparse
from common import *
from scipy.signal import find_peaks
def check():
    q=rad(fb[-1])
    dU=[]
    for dq in np.eye(7)*1e-6:
        a=static_model(chain,bodies,q+dq)[0]
        b=static_model(chain,bodies,q-dq)[0]
        dU.append((a-b)/2e-6)
    print('Gravity model finite difference dU/dq error Nm',max(abs(dU-static_model(chain,bodies,q)[1].sum(axis=1))))
    # Separate servo following and non-rigid external calibration; no load compensation.
    for name,source in [('A',LOG),('B_y160',HOLD)]:
        tt,r,f,o=log(source)
        print(name,'n',len(tt),'range',tt[0],tt[-1],'dt ms',np.percentile(np.diff(tt)*1000,[0,50,99,100]))
        print('max abs output rad',np.max(abs(rad(o)),axis=0))
    s,m=read(LOG/'joints.csv',['velocity_deg_s','effort_Nm'])
    ix=np.flatnonzero((s>=t[first])&(s<=t[last]))
    j=3
    idx=find_peaks(abs(m[ix,j,0]),height=4,distance=15)[0]
    print('Velocity peak intervals s',np.percentile(np.diff(s[ix][idx]),[0,50,100]))
    events=[]
    for p in ix[idx]:
        win=np.array([p-12,p-4,p+6])
        k=np.array([np.argmin(abs(t-u)) for u in s[win]])
        u,v,w=k
        events.append(dict(t=s[p],before_cmd=out[v,j]-out[u,j],before_meas=fb[v,j]-fb[u,j],
            before_lag=(ref[v,j]-fb[v,j])-(ref[u,j]-fb[u,j]),before_effort=m[p-4,j,1]-m[p-12,j,1],
            during_cmd=out[w,j]-out[v,j],during_meas=fb[w,j]-fb[v,j],during_effort=m[p+6,j,1]-m[p-4,j,1]))
    save('j4_events.csv',events)
    for key in list(events[0])[1:]:
        a=np.array([e[key] for e in events])
        print(key,'median',np.median(a),'positive',sum(a>1e-9),'negative',sum(a< -1e-9))
    print('Jointly',sum(e['before_cmd']>0 and e['before_meas']<=deg(dp)+1e-8 and e['before_lag']>0 and e['before_effort']>0 and e['during_meas']>e['during_cmd'] and e['during_effort']<0 for e in events))
    # Offline-only J4 one-axis thought experiment around recorded pose.
    for delta in [-1.,1.]:
        candidate=fb[-1].copy()
        candidate[3]+=delta
        q=rad(candidate)
        p,R,_=robot.fk('right',q)
        solved=robot.solve('right',p,R,rad(fb[-1]))
        print('Synthetic J4 perturbation deg',delta,'IK changes deg',None if solved is None else deg(solved)-fb[-1])
    print('Jerk jump across rest endpoints: acceleration discontinuous, no finite jerk bound')
if __name__=='__main__':check()
