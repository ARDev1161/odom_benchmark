"""Independent scan-only point-to-line ICP candidate. No RF2O code, wheel,
IMU, truth or map input. Disjoint instantaneous scan pairs only.
All thresholds are engineering pilot values, frozen before evaluation.
"""
import math
import numpy as np
from scipy.spatial import cKDTree

def rot(a):
    c,s=math.cos(a),math.sin(a)
    return np.array([[c,-s],[s,c]])

def points(r,amin,step):
    r=np.asarray(r,float);a=amin+step*np.arange(len(r))
    p=np.column_stack((r*np.cos(a),r*np.sin(a)))
    good=np.isfinite(r)&(r>0)
    return p,good

def surface(r,amin,step):
    p,good=points(r,amin,step)
    # Estimate normals only within contiguous, locally smooth surfaces.
    # Discontinuities, invalid beams and scan endpoints are excluded.
    a,b=p[1:-1]-p[:-2],p[2:]-p[1:-1]
    la,lb=np.linalg.norm(a,axis=1),np.linalg.norm(b,axis=1)
    mask=good[:-2]&good[1:-1]&good[2:]&(la>.001)&(lb>.001)&(la<.15)&(lb<.15)
    mask&=(np.einsum("ij,ij->i",a,b)>.85*la*lb)
    t=(a+b)[mask];t=t/np.linalg.norm(t,axis=1)[:,None]
    return p[1:-1][mask],np.column_stack((-t[:,1],t[:,0]))

def fit(a,b,amin,step,dt):
    if not .05<=dt<=.2:return None,"gap"
    if len(a)!=len(b) or not 64<=len(a)<=8192:return None,"geometry"
    ref,n=surface(a,amin,step);src,_=surface(b,amin,step)
    if min(len(ref),len(src))<40:return None,"texture"
    tree=cKDTree(ref)
    # Bounded physical search, fixed before truth comparison. A larger
    # envelope than nominal TB3 motion to allow actual slip.
    max_t=.45*dt;max_yaw=2.5*dt
    # Three yaw starts at zero and symmetric half-envelope. No wheel prior.
    candidates=[]
    for init in (0.,-.5*max_yaw,.5*max_yaw):
        z=np.array([0.,0.,init])
        converged=False
        for iteration in range(20):
            p=src@rot(z[2]).T
            x=p+z[:2]
            dist,idx=tree.query(x,k=1)
            keep=dist<(.12 if iteration<5 else .07)
            if keep.sum()<40:break
            q=ref[idx[keep]];nn=n[idx[keep]];pp=p[keep]
            e=np.einsum("ij,ij->i",nn,x[keep]-q)
            # Huber robust weights (fixed in metric units).
            w=np.minimum(1.,.015/np.maximum(np.abs(e),1e-12))
            J=np.column_stack((nn,-nn[:,0]*pp[:,1]+nn[:,1]*pp[:,0]))
            A=J*np.sqrt(w)[:,None];y=e*np.sqrt(w)
            H=A.T@A;eig=np.linalg.eigvalsh(H)
            if eig[-1]<=0 or eig[0]/eig[-1]<.002:break
            delta=np.linalg.solve(H,-A.T@y)
            if not np.isfinite(delta).all():break
            z+=delta
            if np.linalg.norm(z[:2])>max_t*1.25 or abs(z[2])>max_yaw*1.25:break
            if np.linalg.norm(delta[:2])<1e-4 and abs(delta[2])<1e-4 and iteration>=5:
                converged=True;break
        if not converged or np.linalg.norm(z[:2])>max_t or abs(z[2])>max_yaw:continue
        # Re-evaluate the final correspondence and geometry at the final pose.
        pp=src@rot(z[2]).T;x=pp+z[:2];dist,idx=tree.query(x,k=1)
        keep=dist<.07
        if keep.sum()<40 or keep.mean()<.65:continue
        nn=n[idx[keep]];e=np.einsum("ij,ij->i",nn,x[keep]-ref[idx[keep]])
        J=np.column_stack((nn,-nn[:,0]*pp[keep,1]+nn[:,1]*pp[keep,0]))
        w=np.minimum(1.,.015/np.maximum(np.abs(e),1e-12))
        H=(J*np.sqrt(w)[:,None]).T@(J*np.sqrt(w)[:,None])
        eig=np.linalg.eigvalsh(H)
        if eig[-1]<=0 or eig[0]/eig[-1]<.002:continue
        rms=float(np.sqrt(np.mean(e*e)))
        if rms>.025:continue
        # Symmetric nearest point overlap cost to penalize solutions that
        # align only a tiny subset or exploit long featureless walls.
        reverse=cKDTree(x).query(ref,k=1)[0]
        score=float(np.mean(np.minimum(dist,.07)**2)+np.mean(np.minimum(reverse,.07)**2))
        candidates.append((score,z,rms,float(keep.mean()),float(eig[0]/eig[-1])))
    if not candidates:return None,"unobservable_or_fit"
    candidates.sort(key=lambda x:x[0])
    score,z,rms,overlap,ratio=candidates[0]
    # Competing geometrically different near-equal minima are ambiguous.
    for other,q,*_ in candidates[1:]:
        if other<=score*1.15+1e-7 and (np.linalg.norm(q[:2]-z[:2])>.015 or abs(q[2]-z[2])>.02):
            return None,"ambiguous"
    return dict(dx=float(z[0]),dy=float(z[1]),dyaw=float(z[2]),rms=rms,overlap=overlap,eigen_ratio=ratio,score=score),"ok"

def read_scans(path):
    last=0;geometry=None
    with path.open() as f:
        for line in f:
            t,n,amin,step,amax,rmin,rmax,*v=line.split()
            t,n=int(t),int(n);g=(n,*map(float,(amin,step,amax,rmin,rmax)))
            if t<=last or n!=len(v) or not 64<=n<=8192 or not all(math.isfinite(x) for x in g) or g[2]<=0:raise ValueError("scan geometry")
            if geometry is not None and g!=geometry:raise ValueError("geometry change")
            a=np.array(v,float)
            if not np.isfinite(a).all() or np.any(a<0):raise ValueError("ranges")
            last=t;geometry=g
            yield t,g,a

def run(scans):
    import time
    first=None
    for t,g,r in read_scans(scans):
        if first is None:first=(t,g,r);continue
        lo,_,a=first;first=None
        start=time.perf_counter_ns()
        z,reason=fit(a,r,g[1],g[2],(t-lo)/1e9)
        row=dict(start_ns=lo,end_ns=t,status=reason,wall_ms=(time.perf_counter_ns()-start)/1e6)
        if z:row.update(z)
        yield row

if __name__=="__main__":
    import argparse,json
    from pathlib import Path
    p=argparse.ArgumentParser();p.add_argument("--scans",type=Path,required=True);p.add_argument("--output",type=Path,required=True);a=p.parse_args()
    rows=list(run(a.scans))
    if not rows:raise ValueError("no scan pairs")
    a.output.write_text("".join(json.dumps(r)+"\n" for r in rows))
    print("POINTLINE_PAIRS",len(rows),"accepted",sum(r["status"]=="ok" for r in rows),flush=True)
