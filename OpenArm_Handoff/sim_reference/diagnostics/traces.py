"""Trace analysis and plots. All source CSV files are read-only."""
from common import *
from scipy.signal import find_peaks
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.ticker import MaxNLocator
plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False,
                     'axes.titleweight':'bold','axes.labelcolor':'#19324a','axes.spines.left':False,
                     'axes.spines.bottom':False,'axes.axisbelow':True,'axes.grid':True,
                     'grid.alpha':.2,'grid.linewidth':.65,'lines.linewidth':1.3,
                     'figure.facecolor':'#fcfcfa','axes.facecolor':'#fcfcfa'})
ink='#203853';teal='#008479';red='#c64c31';purple='#75459a';gold='#bd7916'
def graph(ax,title,sub):
    fig=ax.figure
    fig.text(.095,.95,title,weight='bold',size=17,color=ink)
    fig.text(.095,.913,sub,size=10.2,color=ink)
def finish(fig,name):
    fig.savefig(FIG/name,dpi=155)
    plt.close(fig)
s,js=read(LOG/'joints.csv',['position_deg','velocity_deg_s','effort_Nm'])
si=np.searchsorted(s,t).clip(1,len(s)-1)
si-=(abs(s[si-1]-t)<abs(s[si]-t))
mask=(t>=t[first])&(t<=t[last]+.011)
skew=abs(s[si]-t)
print('Controller samples, joint samples, max skew in motion (ms)',len(t),len(s),skew[mask].max()*1e3)
assert skew[mask].max()<.003 and np.max(abs(fb[mask]-js[si[mask],:,0]))<1e-5
vel,eff=js[si,:,1],js[si,:,2]
with (LOG/'can.csv').open() as f:
    cans={ (bus,j):[] for bus in ('can0','can1') for j in range(7) }
    for r in csv.DictReader(f):
        cans[r['bus'],int(r['joint'])-1].append([float(r[k]) for k in ['time_s','interval_ms','socket_drops']])
cans={k:np.array(v)[1:] for k,v in cans.items()}
canstats=[]
for (bus,j),x in cans.items():
    a=x[:,1]
    canstats.append(dict(bus=bus,j=j+1,count=len(a)+1,mean=np.mean(a),p50=np.median(a),p95=np.percentile(a,95),p99=np.percentile(a,99),max_ms=max(a),gaps_ge300=sum(a>=300),nonpositive=sum(a<=0),drops=max(x[:,2])))
save('can.csv',canstats)
print('both buses max',max(r['max_ms'] for r in canstats))
u=t-t[first]
plan,vplan=cubic(u)
e=fb-ref
res=[]
indices=np.flatnonzero(mask)
events=[]
for j in range(7):
    ct,cg,_=cans['can0',j].T
    mt=t[mask];w=abs(vel[mask,j])
    pk=find_peaks(w,height=4,distance=15)[0]
    # Largest interval whose END timestamp is within 50 ms on either side of a sample.
    gaps=np.array([max(cg[a:b]) for a,b in zip(np.searchsorted(ct,mt-.05),np.searchsorted(ct,mt+.05))])
    rest=np.array([np.all(abs(mt[pk]-tt)>.10) for tt in mt])
    for k in pk:events.append(dict(j=j+1,t=mt[k],vel=vel[indices[k],j],gap_ms=gaps[k],error=e[indices[k],j]))
    sub=(mt>=11.90)&(mt<=20.75)
    pos=fb[mask,j][sub]
    edges=np.r_[0,np.flatnonzero(abs(np.diff(pos))>1e-9)+1,len(pos)]
    dt=mt[sub][edges[1:]-1]-mt[sub][edges[:-1]]
    av=lambda a:round(float(np.median(a)),6) if len(a) else None
    step=np.diff(fb[mask,j])
    res.append(dict(j=j+1,max_velocity=max(w),peak_count=len(pk),peak_plan=max(abs(vplan[mask,j])),
        err_abs_max=max(abs(e[mask,j])),rms_error=np.sqrt(np.mean(e[mask,j]**2)),end_error=e[-1,j],
        max_abs_effort=max(abs(eff[mask,j])),plateau_200ms=sum(dt>=.2),max_plateau_s=max(dt),
        post26_ptp=np.ptp(fb[t>=26,j]),peak_gap_median=av(gaps[pk]),nonpeak_gap_median=av(gaps[rest]),
        worst_peak_gap=max(gaps[pk]) if len(pk) else None,angle_step_max=max(abs(step)),
        initial_out_jump=out[first,j]-out[first-1,j]))
save('joint.csv',res)
save('peaks.csv',events)
for tt in [9.859,10.279,10.319,10.379]:
    i=abs(t-tt).argmin()
    print('J4 t, qref, out, fb, error, velocity, effort',*[round(v,6) for v in (t[i],ref[i,3],out[i,3],fb[i,3],e[i,3],vel[i,3],eff[i,3])])
a,b=[abs(t-tt).argmin() for tt in (9.859,10.279)]
print('J4 pre-event effort decreases',sum(np.diff(eff[a:b+1,3])<0),'of',b-a)
# Static holding comparison. URDF model uses world -Z and measured posture.
def staticrows(case,tm,q,y,z,vel,torque):
    meas=np.median(y,axis=0)
    grav=static_model(chain,bodies,rad(meas))[1]
    p=kp*rad(z-y);d=-kd*rad(vel)
    return [dict(case=case,j=i+1,position_deg=meas[i],hold_ptp_deg=np.ptp(y[:,i]),
      reference_deg=np.median(q[:,i]),P_Nm=np.median(p[:,i]),D_Nm=np.median(d[:,i]),
      PD_Nm=np.median((p+d)[:,i]),feedback_Nm=np.median(torque[:,i]),g_model_Nm=grav[i].sum(),
      g_link7_Nm=grav[i,-1],duration=tm[-1]-tm[0]) for i in range(7)]
stat=[]
for label,m in [('initial',(t>1)&(t<7)),('A',(t>26)&(t<t[-1]-.1))]:
    stat+=staticrows(label,t[m],ref[m],fb[m],out[m],vel[m],eff[m])
ht,hr,hf,ho=log(HOLD)
hs,hjs=read(HOLD/'joints.csv',['velocity_deg_s','effort_Nm'])
hidx=np.searchsorted(hs,ht).clip(1,len(hs)-1)
hidx-=(abs(hs[hidx-1]-ht)<abs(hs[hidx]-ht))
valid=abs(hs[hidx]-ht)<.003
stat+=staticrows('B_y160',ht[valid],hr[valid],hf[valid],ho[valid],*np.moveaxis(hjs[hidx[valid]],2,0))
save('gravity.csv',stat)
# Derive FK per unique configuration. Separate pose vs reference from pose vs final A.
def fks(degrees):
    uq,inv=np.unique(degrees,axis=0,return_inverse=True)
    k=[pose(q)[:2] for q in uq]
    return np.array([a for a,b in k])[inv],np.array([b for a,b in k])[inv]
pr,Rr=fks(ref);pf,Rf=fks(fb)
p_err=norm(pf-pr);o_err=angle(Rf@np.swapaxes(Rr,1,2))
print('motion peak reference-FK mm deg',max(p_err[mask]),max(o_err[mask]))
print('post 26s FK A mm range',np.percentile(norm(pf[t>=26]-A),[0,50,100]))
np.savetxt(D/'fk.csv',np.column_stack([t,pr,pf,p_err,o_err,norm(pf-A),angle(Rf)]),delimiter=',',fmt='%.9f',
           header='time_s,rx_mm,ry_mm,rz_mm,fx_mm,fy_mm,fz_mm,tracking_mm,tracking_deg,to_A_mm,to_A_deg',comments='')
# Position/velocity/effort/error/CAN for each axis, no smoothing.
for j in range(7):
    ct,cg,_=cans['can0',j].T
    fig,axs=plt.subplots(5,1,sharex=True,figsize=(11,9))
    fig.subplots_adjust(left=.10,right=.975,top=.86,bottom=.073,hspace=.22)
    graph(axs[0],f'J{j+1}   /   Tracking during the A move', 'ROS right channel   •   22 Dec 2026   •   A inferred by FK   •   Plan reconstructed from start and final command')
    p=axs[0]
    p.plot(t,plan[:,j],color=gold,lw=3,label='Plan (reconstructed)',alpha=.65)
    p.plot(t,ref[:,j],color=purple,lw=1.75,label='JTC reference')
    p.plot(t,out[:,j],color=ink,ls='--',lw=1,label='JTC output')
    p.plot(t,fb[:,j],color=teal,label='Measured via ROS')
    p.legend(ncol=4,fontsize=9,loc='lower left',bbox_to_anchor=(0,.99),frameon=False)
    axs[1].plot(t,e[:,j],color=red)
    axs[2].plot(s,js[:,j,1],color=teal,lw=1)
    axs[2].plot(t,vplan[:,j],color=ink,ls='--',label='Planned')
    axs[2].legend(loc='upper right',fontsize=8,frameon=False)
    axs[3].plot(s,js[:,j,2],color=purple,lw=1)
    axs[4].scatter(ct,cg,s=1.4,color=ink,alpha=.56)
    window=(t>7)&(t<26.5)
    for ax,label,vals in zip(axs,['Position (°)','Actual − ref (°)','Speed (°/s)','Effort (N·m)','RX gap (ms)'],
        [np.r_[plan[window,j],ref[window,j],out[window,j],fb[window,j]],e[window,j],np.r_[vel[window,j],vplan[window,j]],eff[window,j],cg]):
        ax.set_xlim(7,26.5)
        margin=max(.001,.08*np.ptp(vals))
        ax.set_ylim(min(vals)-margin,max(vals)+margin)
        ax.yaxis.set_major_locator(MaxNLocator(4));ax.set_ylabel(label)
        for tt in (t[first],t[last]):ax.axvline(tt,color=ink,lw=.7,ls=':')
    axs[-1].set_xlabel('Time from start of recording (s)')
    finish(fig,f'J{j+1}.png')
fig,axs=plt.subplots(4,1,sharex=True,figsize=(10,8))
fig.subplots_adjust(left=.11,right=.97,top=.845,bottom=.08,hspace=.22)
graph(axs[0],'J4   /   A delayed catch-up','10.279–10.379 s   •   JTC output +0.077°    /    measured +0.699°    /    feedback peak 13.29°/s')
m=(t>=9.79)&(t<=10.55)
for z,color,label in [(plan,gold,'Plan*'),(ref,purple,'JTC reference'),(out,ink,'JTC output'),(fb,teal,'Actual')]:
    axs[0].plot(t[m],z[m,3],drawstyle='default' if z is plan else 'steps-post',color=color,label=label)
axs[0].legend(ncol=4,loc='lower left',bbox_to_anchor=(0,.99),frameon=False,fontsize=9)
axs[1].plot(t[m],eff[m,3],color=purple,label='Torque (N·m)')
axs[1].plot(t[m],-e[m,3],color=red,ls='--',label='Ref − actual (°)')
axs[1].legend(loc='lower left',frameon=False,ncol=2,fontsize=8)
axs[2].plot(t[m],vel[m,3],color=teal);axs[2].plot(t[m],vplan[m,3],color=ink,ls='--')
ct,cg,_=cans['can0',3].T
axs[3].scatter(ct,cg,s=9,color=ink)
for ax,label in zip(axs,['Angle (°)','N·m / °','Speed (°/s)','RX gap (ms)']):
    ax.set_ylabel(label);ax.set_xlim(9.8,10.54);ax.axvspan(10.279,10.379,color=gold,alpha=.13)
axs[3].set_xlabel('Recording time (s)     •     *Reconstructed, not a captured action goal')
finish(fig,'J4_zoom.png')
fig,axs=plt.subplots(3,1,figsize=(10,7.8))
fig.subplots_adjust(left=.11,right=.97,top=.855,bottom=.1,hspace=.5)
graph(axs[0],'End point   /   Model-based tracking','World to J7 child   •   Feedback FK versus JTC reference FK   •   External TCP not measured')
for ax,x,label in zip(axs[:2],[p_err,o_err],['Position (mm)','Orientation (°)']):
    ax.plot(t,x,color=teal);ax.set_xlim(6,31);ax.set_ylabel(label)
    ax.axvspan(t[first],t[last],color=ink,alpha=.055);ax.set_xlabel('Recording time (s)')
with (D/'contributions.csv').open() as f:rr=list(csv.DictReader(f))
for k,(name,label,col) in enumerate([('A_last','A • 3.44 mm',teal),('B_y160_last','B* • 5.03 mm',ink),('A_terminal_rounded','A • 7.94 mm (terminal)',gold)]):
    bars=[float(v['projected_mm']) for v in rr if v['case']==name]
    axs[2].bar(np.arange(7)+(k-1)*.25,bars,width=.23,color=col,label=label)
axs[2].set_ylabel('Signed share (mm)');axs[2].axhline(0,color=ink,lw=.8)
axs[2].set_xticks(range(7),[f'J{i}' for i in range(1,8)])
axs[2].legend(loc='upper right',ncol=2,fontsize=8,frameon=False)
axs[2].set_xlabel('Exact finite FK contributions projected along error    •    B* has Y = −160 mm')
finish(fig,'FK.png')
fig,ax=plt.subplots(3,2,figsize=(11,7),sharex=True,sharey='col')
fig.subplots_adjust(left=.11,right=.975,top=.82,bottom=.13,hspace=.25,wspace=.2)
graph(ax[0,0],'J4   /   Command steps before and after MIT packing','Offline replay with recorded timestamps   •   100 Hz controller   •   Integer codes come from the installed encoder')
for (a,b),(hz,spl) in zip(ax,[(50,0),(100,0),(100,1)]):
    stamp=t[first:last+1]-t[first]
    r,x,_,c=run_jtc(hz,spl,stamp)
    a.step(stamp[1:],np.diff(x[:,3]),color=teal,where='mid')
    b.step(stamp[1:],np.diff(c[:,3]),color=ink,where='mid')
    a.set_ylabel(f"{hz} Hz\n"+("splines" if spl else "none"),rotation=0,labelpad=34)
    a.set_xlim(8.62,8.98);b.set_yticks([0,1,2]);a.set_yticks([0,.015,.03])
ax[0,0].set_title('JTC output (degrees per update)');ax[0,1].set_title('Predicted MIT position (counts per update)')
for a in ax[-1]:a.set_xlabel('Time from motion start (s)')
fig.text(.11,.02,'1 count = 0.02186°    •    No TX payloads were present in the original log.',fontsize=10,color=ink)
finish(fig,'MIT.png')
