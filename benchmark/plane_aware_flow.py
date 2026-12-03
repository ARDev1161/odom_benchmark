"""Experimental metric plane-aware camera flow, with explicit external geometry.

Each camera frame has its own calibrated height above a common horizontal
plane and rotation camera->yaw-local level axes. Roll/pitch can come from
IMU, but that creates shared lineage; this is not independent IMU evidence.
No truth, wheel speeds, ground map or commands in the estimator.
"""
import math
import cv2
import numpy as np

DOWN=np.array([[0.,-1.,0.],[-1.,0.,0.],[0.,0.,-1.]])

def rotation_ok(r):
    return r.shape==(3,3) and np.isfinite(r).all() and np.max(np.abs(r.T@r-np.eye(3)))<1e-6 and abs(np.linalg.det(r)-1)<1e-6

def project(points,k,r,height):
    p=np.asarray(points,dtype=float)
    k=np.asarray(k,dtype=float);r=np.asarray(r,dtype=float)
    if p.ndim!=2 or p.shape[1]!=2 or not np.isfinite(p).all():raise ValueError("pixel coordinates")
    if k.shape!=(3,3) or not np.isfinite(k).all() or k[0,0]<=0 or k[1,1]<=0 or not np.allclose(k[2],[0,0,1]):raise ValueError("intrinsics")
    if not rotation_ok(r) or not math.isfinite(height) or not .02<=height<=2.:raise ValueError("plane geometry")
    rays=np.column_stack((p,np.ones(len(p))))@np.linalg.inv(k).T@r.T
    valid=rays[:,2]<-.25
    out=np.zeros((len(p),2))
    out[valid]=rays[valid,:2]*(-height/rays[valid,2,None])
    return out,valid

def fit_metric(a,b,dt,threshold=.0015):
    if not .025<=dt<=.15:return None,"time"
    if len(a)<12:return None,"coverage"
    if min(np.ptp(a,axis=0))<.015 or min(np.ptp(b,axis=0))<.015:return None,"coverage"
    m,inliers=cv2.estimateAffinePartial2D(a,b,method=cv2.RANSAC,ransacReprojThreshold=threshold)
    if m is None or inliers is None:return None,"fit"
    keep=inliers.ravel().astype(bool)
    if keep.sum()<12 or keep.mean()<.65:return None,"inliers"
    x,y=a[keep],b[keep]
    if min(np.ptp(x,axis=0))<.015 or min(np.ptp(y,axis=0))<.015:return None,"coverage"
    xc,yc=x.mean(axis=0),y.mean(axis=0)
    dx,dy=x-xc,y-yc
    if np.linalg.svd(dx,compute_uv=False)[-1]<.005:return None,"coverage"
    scale=math.hypot(m[0,0],m[1,0])
    if abs(scale-1)>.035:return None,"plane_scale"
    u,_,vt=np.linalg.svd(dx.T@dy)
    rot=vt.T@u.T
    if np.linalg.det(rot)<0:return None,"reflection"
    t=yc-rot@xc
    residual=y-(x@rot.T+t)
    rms=float(np.sqrt(np.mean(np.sum(residual**2,axis=1))))
    delta=-math.atan2(rot[1,0],rot[0,0])
    if abs(delta)>.2 or rms>threshold:return None,"motion"
    d=-rot.T@t
    c,s=math.cos(delta/2),math.sin(delta/2)
    v=np.array([[c,s],[-s,c]])@d/dt
    if not np.isfinite(v).all() or np.linalg.norm(v)>1.:return None,"motion"
    return dict(vx=float(v[0]),vy=float(v[1]),wz=delta/dt,inliers=int(keep.sum()),quality=float(keep.mean()),residual_m=rms,fit_scale=scale),"ok"

def estimate_tracks(p,q,dt,k,r0,r1,h0,h1):
    if len(p)!=len(q):raise ValueError("track identity")
    a,va=project(p,k,r0,h0);b,vb=project(q,k,r1,h1)
    keep=va&vb
    return fit_metric(a[keep],b[keep],dt)

def estimate(a,b,dt,k,r0,r1,h0,h1):
    if a.shape!=b.shape or a.ndim!=2:return None,"shape"
    p=cv2.goodFeaturesToTrack(a,120,.015,7,blockSize=5)
    if p is None or len(p)<12:return None,"texture"
    q,st,_=cv2.calcOpticalFlowPyrLK(a,b,p,None,winSize=(21,21),maxLevel=3)
    if q is None:return None,"tracking"
    back,sb,_=cv2.calcOpticalFlowPyrLK(b,a,q,None,winSize=(21,21),maxLevel=3)
    if back is None:return None,"tracking"
    good=(st.ravel()==1)&(sb.ravel()==1)&(np.linalg.norm(back-p,axis=2).ravel()<.8)
    return estimate_tracks(p.reshape(-1,2)[good],q.reshape(-1,2)[good],dt,k,r0,r1,h0,h1)
