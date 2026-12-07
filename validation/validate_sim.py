import numpy as np

# ---------- mirror of the MATLAB project ----------
class P:
    R=0.05; d=0.235; vMax=0.6; wMax=1.5; tau=0.10
    fov=np.deg2rad(87); dCamMin=0.15; dCamMax=4.0; camRate=30; sigmaD=0.005
    nRays=64; halfFront=np.deg2rad(15); dCorner=0.50
    Dref=0.5; v0=0.15
    Kp=1.5; Kd=0.8; Ktheta=2.0; vApproche=0.10; wTurn=0.6; signTurn=-1
    epsPsi=np.deg2rad(5); margeD=0.10
    dt=0.01; T=120
p=P()

def wrap(a): return (a+np.pi)%(2*np.pi)-np.pi

def camera(pose, murs):
    x,y,psi = pose
    pts=[]; d_front=np.inf
    for a in psi+np.linspace(-p.fov/2,p.fov/2,p.nRays):
        u=np.array([np.cos(a),np.sin(a)])
        best=np.inf
        for (A,B) in murs:
            A=np.array(A); B=np.array(B); v=B-A
            M=np.column_stack([u,-v])
            if abs(np.linalg.det(M))<1e-12: continue
            sol=np.linalg.solve(M, np.array(A)-np.array([x,y]))
            s,k2=sol
            if s>0 and 0<=k2<=1 and s<best: best=s
        if best<p.dCamMax:
            sn=best+p.sigmaD*np.random.randn()
            pts.append(np.array([x,y])+sn*u)
        if best<np.inf and abs(wrap(a-psi))<p.halfFront:
            d_front=min(d_front,best)
    if len(pts)<3: return np.nan,np.nan,d_front,len(pts)
    pts=np.array(pts)
    dHits=np.linalg.norm(pts-np.array([x,y]),axis=1)
    pts=pts[dHits<=dHits.min()+0.4]
    if len(pts)<3: return np.nan,np.nan,d_front,len(pts)
    tol=0.02; bestInl=0; bestPts=None
    for _ in range(200):
        i,j=np.random.randint(0,len(pts),2)
        P1,P2=pts[i],pts[j]
        if np.linalg.norm(P2-P1)<0.2: continue
        u=(P2-P1)/np.linalg.norm(P2-P1)
        nl=np.array([-u[1],u[0]])
        d=np.abs((pts-P1)@nl)
        inl=(d<tol).sum()
        if inl>bestInl:
            bestInl=inl; bestPts=pts[d<tol]
    if bestInl<3 or bestPts is None: return np.nan,np.nan,d_front,len(pts)
    c=bestPts.mean(0); Xc=bestPts-c
    _,_,V=np.linalg.svd(Xc,full_matrices=False)
    t=V[0]; a=wrap(np.arctan2(t[1],t[0])-psi)
    if a>np.pi/2: a-=np.pi
    if a<-np.pi/2: a+=np.pi
    n=np.array([-t[1],t[0]])
    ey=np.array([-np.sin(psi),np.cos(psi)])
    if (c-np.array([x,y]))@n < 0: n=-n
    D=(c-np.array([x,y]))@n * np.sign(n@ey)
    if abs(D)<p.dCamMin or abs(D)>p.dCamMax: D=np.nan
    return D,a,d_front,len(pts)

def inverse(vC,wC):
    vR=vC+wC*p.d/2; vL=vC-wC*p.d/2
    vmax=np.max(np.abs([vR,vL]))
    if vmax>p.vMax:
        e=(vR-vL)/2
        vc=np.sign(vC)*min(abs(vC),max(p.vMax-abs(e),0))
        vR=vc+e; vL=vc-e
    return vL,vR

def controller(etat,X,D,psi_rel,d_front,nh):
    etat['tMode']+=1
    wSpin=0.8
    m=etat['mode']
    if m==1:
        v=0.0
        if np.isnan(psi_rel): w=0.3*etat['side']
        else:
            err=wrap(psi_rel+etat['side']*np.pi/2)
            w=np.clip(p.Ktheta*err,-wSpin,wSpin)
            if abs(err)<p.epsPsi or d_front<0.6:
                etat['mode']=2; etat['tMode']=0; etat['psiLock']=X[2]
    elif m==2:
        v=p.vApproche
        w=p.Ktheta*wrap(etat['psiLock']-X[2])
        if d_front<=p.Dref+p.margeD: etat['mode']=3; etat['tMode']=0
        elif etat['tMode']*p.dt>40: etat['mode']=1; etat['tMode']=0
    elif m==3:
        v=0.0
        if not np.isnan(psi_rel): w=np.clip(p.Ktheta*wrap(psi_rel),-wSpin,wSpin)
        else: w=0.3*etat['side']
        if not np.isnan(psi_rel) and abs(psi_rel)<p.epsPsi: etat['mode']=4; etat['tMode']=0
        elif etat['tMode']*p.dt>20: etat['mode']=1; etat['tMode']=0
    elif m==4:
        v=p.v0
        if not(np.isnan(D) or np.isnan(psi_rel)):
            if np.sign(D)!=0: etat['side']=np.sign(D)
            e=abs(D)-p.Dref
            w=np.clip(etat['side']*p.Kp*e+p.Kd*psi_rel,-p.wMax,p.wMax)
            etat['wLast']=w
        else: w=etat['wLast']
        if d_front<p.dCorner: etat['mode']=5; etat['tMode']=0
    elif m==5:
        v=0.0; w=p.wTurn*p.signTurn
        if d_front>1.0 and nh>=2 and not np.isnan(D) and not np.isnan(psi_rel) \
           and abs(abs(D)-p.Dref)<0.20 and abs(psi_rel)<np.deg2rad(20):
            etat['mode']=4; etat['tMode']=0
        elif etat['tMode']*p.dt>12: etat['mode']=1; etat['tMode']=0
    return etat,v,w

def sim(seed=3, verbose=True):
    np.random.seed(seed)
    murs=[((-1,1),(5,1)),((5,1),(5,-15))]
    X=np.array([0.0,0.2,0.0]); vL=vR=0.0
    etat=dict(mode=1,tMode=0,side=1,wLast=0.0,psiLock=0.0)
    Dmeas=psiMeas=np.nan; dFront=np.inf; nh=0
    camT=1/p.camRate; tNext=0.0
    dt=p.dt; N=round(p.T/dt)
    logs=[]
    for k in range(N):
        t=k*dt
        if t+1e-9>=tNext:
            Dmeas,psiMeas,dFront,nh=camera(X,murs)
            tNext=t+camT
        etat,vc,w=controller(etat,X,Dmeas,psiMeas,dFront,nh)
        vl,vr=inverse(vc,w)
        vL+=dt*(vl-vL)/p.tau; vR+=dt*(vr-vR)/p.tau
        vL=np.clip(vL,-p.vMax,p.vMax); vR=np.clip(vR,-p.vMax,p.vMax)
        vC=(vL+vR)/2; wC=(vR-vL)/p.d
        X=X+dt*np.array([vC*np.cos(X[2]),vC*np.sin(X[2]),wC]); X[2]=wrap(X[2])
        logs.append((t,*X,etat['mode'],Dmeas,psiMeas,vC,wC))
    logs=np.array(logs)
    return logs,etat

def perf(logs):
    t,x,y,psi,mode,D,psir,vc,wc = logs.T
    dist=np.sum(np.hypot(np.diff(x),np.diff(y)))
    m4=(mode==4)&~np.isnan(D)
    e=np.abs(D[m4])-p.Dref
    res=dict(dist=dist,tSuivi=m4.sum()*p.dt)
    if m4.any():
        res['rms_D']=np.sqrt(np.mean(e**2)); res['max_D']=np.max(np.abs(e))
        res['rms_psi']=np.rad2deg(np.sqrt(np.mean(psir[m4]**2)))
        res['iae']=np.trapezoid(np.abs(e),t[m4])
        k0=np.where(m4)[0][0]; band=0.05*p.Dref
        idx=np.where(m4&(np.abs(D)-p.Dref>band))[0]
        idx=idx[idx>=k0]
        res['t5']= (t[idx[-1]]-t[k0]) if len(idx) else 0.0
    return res

# kinematics unit checks
def kin(vL,vR):
    return (vL+vR)/2,(vR-vL)/p.d,(p.d*(vL+vR))/(2*(vR-vL)) if abs(vR-vL)>1e-12 else np.inf
vc,wc,rc=kin(0.3,0.6)
assert abs(vc-0.45)<1e-12 and abs(wc-1.2765957446808511)<1e-9 and abs(rc-0.3525)<1e-9
assert abs(kin(0.08825,0.11175)[1]-0.1)<1e-12 and abs(kin(0.08825,0.11175)[2]-1.0)<1e-12

ok=True
for seed in [1,3,7,42]:
    logs,etat=sim(seed)
    r=perf(logs)
    x,y,psi=logs[-1,1],logs[-1,2],logs[-1,3]
    leg2 = 4.3<x<4.7 and abs(wrap(psi+np.pi/2))<np.deg2rad(5)
    finalD=abs(x-5.0)
    # regime permanent : 30 dernieres secondes
    m=(logs[:,0]>logs[-1,0]-30)&(logs[:,4]==4)&~np.isnan(logs[:,5])
    e_ss=np.abs(logs[m,5])-p.Dref
    rms_ss=np.sqrt(np.mean(e_ss**2)); max_ss=np.max(np.abs(e_ss))
    rms_psi_ss=np.rad2deg(np.sqrt(np.mean(logs[m,6]**2)))
    print(f"seed {seed}: modes={sorted(set(logs[:,4].astype(int)))}, "
          f"end=({x:.2f},{y:.2f},{np.rad2deg(psi):.1f}deg), |D_end|={finalD:.4f}, "
          f"SS: rms_D={rms_ss:.4f}, max_D={max_ss:.4f}, rms_psi={rms_psi_ss:.2f}deg, dist={r['dist']:.1f}m")
    ok &= leg2 and finalD<0.6 and rms_ss<0.06 and max_ss<0.15

# open-loop checks
T=15; dt=p.dt; N=round(T/dt)
X=np.zeros(3); traj=[]
for _ in range(N):
    vC,wC=kin(0.3,0.6)[:2]
    X=X+dt*np.array([vC*np.cos(X[2]),vC*np.sin(X[2]),wC])
    traj.append([X[0],X[1]])
traj=np.array(traj); xs,ys=traj[:,0],traj[:,1]
# circle fit (Kasa)
A=np.column_stack([xs,ys,np.ones_like(xs)]); b=xs**2+ys**2
s=np.linalg.lstsq(A,b,rcond=None)[0]
r=np.sqrt(s[2]+s[0]**2/4+s[1]**2/4)
print(f"open loop vR=2vL: fitted R_CIR={r:.4f} m (theory 0.3525 m), wC={wc:.4f} rad/s")
ok &= abs(r-0.3525)<0.01

print("VALIDATION:", "PASS" if ok else "FAIL")
