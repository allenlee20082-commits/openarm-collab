"""Reproducible kinematics, interpolation and model clearance checks. No ROS init."""
from common import *
from scipy.interpolate import CubicHermiteSpline
from model_geometry import link_transforms, mesh_distances, origin

def links(x,y):
    return link_transforms(root,x,y)

def kinematics():
    gen=np.random.default_rng(20261223)
    worst=np.zeros(4)
    for side in ('right','left'):
        lo,hi=robot.limits[side].T
        for q in [np.zeros(7),rad(q0),rad(q1),*gen.uniform(lo,hi,(25,7))]:
            p,R,J=robot.fk(side,q)
            alt=links(q,q)[robot.tips[side]]
            h=1e-6; vals=[]
            for e in np.eye(7):
                a,B,_=robot.fk(side,q+e*h)
                b,C,_=robot.fk(side,q-e*h)
                vals.append(np.r_[a-b,Rotation.from_matrix(B@C.T).as_rotvec()]/(2*h))
            diff=np.abs(J-np.array(vals).T)
            worst=np.maximum(worst,[max(abs(alt[:3,3]-p)),abs(alt[:3,:3]-R).max(),diff[:3].max(),diff[3:].max()])
    print('FK scipy p R, FD Jp Jw max',worst)
    assert worst.max()<1e-7
    p0,R0,J0=pose(q0)
    for name,q in [('zero',np.zeros(7)),('seed',q0),('goal',q1)]:
        p,R,J=pose(q)
        sv=np.linalg.svd(np.diag([1,1,1,.2,.2,.2])@J,compute_uv=False)
        print(name,'p mm',p,'rank',np.linalg.matrix_rank(J),'weighted min sv, cond',sv[-1],sv[0]/sv[-1] if sv[-1]>0 else np.inf)
    rows=[]
    for u in np.linspace(0,1,201):
        q=q0+(q1-q0)*u
        p,R,J=pose(q)
        sv=np.linalg.svd(np.diag([1,1,1,.2,.2,.2])@J,compute_uv=False)
        rows.append(dict(fraction=u,smallest=sv[-1],condition=sv[0]/sv[-1],
                         closest_limit_deg=(np.minimum(q-deg(robot.limits['right'][:,0]),deg(robot.limits['right'][:,1])-q)).min(),
                         deviation_from_line_mm=norm(p-(p0+(A-p0)*u))))
    save('condition.csv',rows)
    print('linear path phase extrema',[(k,min(r[k] for r in rows),max(r[k] for r in rows)) for k in rows[0]])
    sol=deg(robot.solve('right',A/1000,np.eye(3),rad(q0)))
    print('A solve vs recorded angle max',max(abs(sol-q1)),'residual mm deg',norm(pose(sol)[0]-A),angle(pose(sol)[1]))
    assert max(abs(sol-q1))<1e-5
    seeds=rad(q0)+gen.uniform(-dp,dp,(128,7))
    solutions=[robot.solve('right',A/1000,np.eye(3),q) for q in seeds]
    x=deg(np.array([q for q in solutions if q is not None]))
    print('128 perturbations one count per axis successes',len(x),'max deviation from nominal deg',abs(x-sol).max(),'ranges',np.ptp(x,axis=0))
    solves=[]
    for tname,target in [('A',A),('B',[20,-152.5,271]),('B_y160',[20,-160,271])]:
        for name,start in [('zero',np.zeros(7)),('seed',q0),('held_A',fb[-1])]:
            s=robot.solve('right',np.array(target)/1000,np.eye(3),rad(start))
            if s is not None:solves.append(dict(target=tname,seed=name,delta_deg=max(abs(deg(s)-start)),**{f'J{i+1}':a for i,a in enumerate(deg(s))}))
            else:print('failed IK',tname,name)
    save('ik.csv',solves)
    print('IK deg',[(r['target'],r['seed'],round(r['delta_deg'],3)) for r in solves])

def contribution(name,r,f,target):
    # Exact finite displacement Shapley sum. Projection is signed along total error.
    p0,R0,J=pose(r)
    p,R,_=pose(f)
    e=p-p0
    pos={mask:pose(np.where((mask>>np.arange(7))&1,f,r))[0] for mask in range(128)}
    vectors=[]
    for j in range(7):
        v=sum((pos[m | (1<<j)]-pos[m])/(7*math.comb(6,m.bit_count())) for m in range(128) if not (m>>j)&1)
        vectors.append(v)
    np.testing.assert_allclose(np.sum(vectors,axis=0),e,atol=1.e-9)
    proj=np.array(vectors)@(e/norm(e))
    print(name,'ref',p0,'actual',p,'dq',f-r,'FK target mm deg',norm(p-target),angle(R),'vector',e,'projections',proj)
    return [dict(case=name,joint=j+1,angle_error_deg=f[j]-r[j],dx_mm=v[0],dy_mm=v[1],dz_mm=v[2],
            norm_mm=norm(v),projected_mm=proj[j],linear_mm=norm(J[:3,j]*rad(f[j]-r[j]))*1e3) for j,v in enumerate(vectors)]

def bench():
    # Times are the real state timestamps. Sample time and command time differ by 10 ms.
    stamp=t[first:last+6]-t[first]
    metrics=[]
    for hz in (50,75,100,200):
        n=math.ceil(T*hz);knots=np.arange(n+1)/n*T
        q,v=cubic(knots)
        # exact extrema of cubic Hermite segments after truncating timestamps to ns
        cs=CubicHermiteSpline(np.trunc(knots*1.e9)/1.e9,rad(q),rad(v))
        extra=np.concatenate([r for r in cs.derivative(2).roots(extrapolate=False) if len(r)>0])
        mv=abs(cs(np.r_[cs.x,extra[np.isfinite(extra)]],1)).max()
        extra=np.concatenate([r for r in cs.derivative().roots(extrapolate=False) if len(r)>0])
        ys=cs(np.r_[cs.x,extra[np.isfinite(extra)]])
        over=max(0.,np.max(ys-rad(q).max(axis=0)),np.max(rad(q).min(axis=0)-ys))
        for spl in (0,1):
            a,b,vel,c=run_jtc(hz,spl,stamp)
            use=stamp+.01<T
            diff=np.diff(b[use,3]);di=np.diff(c[use,3])
            exact=cubic(stamp+.01)[0]
            if not spl and hz==50:
                np.testing.assert_allclose(a,ref[first:last+6],atol=1e-9,rtol=0)
                np.testing.assert_allclose(b,out[first:last+6],atol=1e-9,rtol=0)
            assert np.max(abs(c-coded(b)))<=1
            metrics.append(dict(hz=hz,method='splines' if spl else 'none',points=n+1,
             saved_ref_diff_deg=abs(a-ref[first:last+6]).max(),saved_out_diff_deg=abs(b-out[first:last+6]).max(),
             max_delta_from_ideal_deg=abs(b-exact).max(),max_j4_step_deg=max(abs(diff)),
             max_abs_slope_deg_s=max(abs(diff/np.diff(stamp[use]))),hold_pct=100*np.mean(diff==0),
             encoded_hold_pct=100*np.mean(di==0),count_ge2=int(sum(abs(di)>=2)),max_counts=max(abs(di)),
             analytic_hermite_max_velocity_rad_s=mv if spl else '',analytic_overshoot_rad=over if spl else ''))
    save('jtc.csv',metrics)
    # Same two positions and opposite nonzero tangents. At midpoint, spline leaves envelope.
    r=run_jtc(50,True,np.arange(11)*.001,True)[0]
    print('synthetic equal endpoints inconsistent tangents overshoot deg',abs(r[:,3]).max())
    print('dynamics J1..7 vmax deg/s',1.5*abs(q1-q0)/T,'peak acceleration',6*abs(q1-q0)/T**2,'interior jerk',12*abs(q1-q0)/T**3)
    print('transition',out[first]-out[first-1])
    for hz in [50,75,100,200]:
        x=np.loadtxt(FREQ/f'mock_{hz}.csv',delimiter=',',skiprows=1)[:,4]
        changed=np.flatnonzero(abs(np.diff(x))>1e-10)
        x=x[changed[0]:changed[-1]+2]
        print('archived mock check',hz, max(np.diff(x)),100*np.mean(np.diff(x)==0),sum(np.diff(coded(x))>=2))
    print('finite velocity diagnostic limit rad/s',.025)

def meshes():
    left={}
    with (LOG/'controller.csv').open() as f:
        for row in csv.DictReader(f):
            if row['side']=='left' and float(row['time_s'])<=t[first]:left[int(row['joint'])]=float(row['feedback_deg'])
    y=rad([left[i] for i in range(1,8)])
    samples=rad(q0+np.linspace(0,1,201)[:,None]*(q1-q0))
    items,pairs,data=mesh_distances(root,samples,y)
    rows=[]
    for a,b in pairs:
        x=data[(data[:,1]==a)&(data[:,2]==b)]
        rows.append(dict(mesh_a=a,link_a=items[a],link_b=items[b],distance_mm=x[:,3].min()*1000,phase=x[x[:,3].argmin(),0]/200))
    rows.sort(key=lambda l:l['distance_mm'])
    print('FCL left degrees',deg(y),'surfaces, pairs, <=0',len(items),len(rows),sum(r['distance_mm']<=0 for r in rows),'closest',rows[0])
    save('surface_check.csv',rows)

if __name__=='__main__':
    kinematics()
    h=log(HOLD)
    # Last quiescent sample of each log plus one pasted terminal result with rounded angles.
    save('contributions.csv',contribution('A_last',ref[-1],fb[-1],A)+contribution('B_y160_last',h[1][-1],h[2][-1],[20,-160,271])+
         contribution('A_terminal_rounded',np.array([-7.17534846,.06130201,-.40995504,17.16808983,.42078438,9.99228737,-.06339888]),np.array([-5.60630482,-.62292276,-.1420701,15.68235363,1.10377541,8.44770687,-.71035051]),A))
    bench()
    meshes()
