"""Candidate contrast-normalized and phase-initialized floor optical flow.
Flat, level ground and constant calibrated height are explicit pilot assumptions.
No IMU compensation: independent yaw fit from images. Non-overlapping pairs.
"""
import math
import cv2
import numpy as np

def estimate(a,b,dt,height,focal):
    if a.shape!=b.shape or a.ndim!=2 or not .025<=dt<=.15:
        return None,"shape_or_time"
    if not (height>0 and focal>0):
        return None,"calibration"
    # Do not amplify a genuinely featureless or quantization-only image.
    if min(float(a.std()),float(b.std()))<2.:return None,"raw_texture"
    if min(float(np.mean(np.abs(cv2.Laplacian(x,cv2.CV_32F)))) for x in (a,b))<.5:return None,"raw_texture"
    clahe=cv2.createCLAHE(clipLimit=2.,tileGridSize=(8,6))
    a,b=clahe.apply(a),clahe.apply(b)
    window=cv2.createHanningWindow((a.shape[1],a.shape[0]),cv2.CV_32F)
    shift,response=cv2.phaseCorrelate(a.astype(np.float32),b.astype(np.float32),window)
    seed=np.asarray(shift,dtype=np.float32) if response>=.12 and np.linalg.norm(shift)<=.35*min(a.shape) else None
    p=cv2.goodFeaturesToTrack(a,180,.01,5,blockSize=5)
    if p is None or len(p)<12:return None,"texture"
    q,st,_=cv2.calcOpticalFlowPyrLK(a,b,p,p+seed if seed is not None else None,winSize=(25,25),maxLevel=3,flags=cv2.OPTFLOW_USE_INITIAL_FLOW if seed is not None else 0)
    if q is None:return None,"tracking"
    back,sb,_=cv2.calcOpticalFlowPyrLK(b,a,q,q-seed if seed is not None else None,winSize=(25,25),maxLevel=3,flags=cv2.OPTFLOW_USE_INITIAL_FLOW if seed is not None else 0)
    if back is None:return None,"tracking"
    good=(st.ravel()==1)&(sb.ravel()==1)&(np.linalg.norm(back-p,axis=2).ravel()<.8)
    p,q=p.reshape(-1,2)[good],q.reshape(-1,2)[good]
    if len(p)<12:return None,"tracking"
    center=np.array([(a.shape[1]-1)/2,(a.shape[0]-1)/2])
    p,q=p-center,q-center
    m,inliers=cv2.estimateAffinePartial2D(p,q,method=cv2.RANSAC,ransacReprojThreshold=1.2)
    if m is None:return None,"fit"
    keep=inliers.ravel().astype(bool)
    if keep.sum()<12 or keep.mean()<.65:return None,"inliers"
    if min(np.ptp(p[keep],axis=0))<35:return None,"coverage"
    scale=math.hypot(m[0,0],m[1,0])
    yaw=math.atan2(m[1,0],m[0,0])
    if abs(scale-1)>.035 or abs(yaw)>.2:return None,"nonplanar"
    # Gazebo pitch +pi/2: optical right=-body Y, down=-body X.
    # Image transform p2=R(yaw)*p1+t. Recover camera translation
    # in the initial body frame, then express in midpoint body axes.
    rot=np.array([[math.cos(yaw),-math.sin(yaw)],[math.sin(yaw),math.cos(yaw)]])
    old=(rot.T@m[:,2])[::-1]*height/focal
    mid=np.array([[math.cos(yaw/2),math.sin(yaw/2)],[-math.sin(yaw/2),math.cos(yaw/2)]])@old
    v=mid/dt
    residual=q[keep]-(p[keep]@m[:,:2].T+m[:,2])
    rms=float(np.sqrt(np.mean(np.sum(residual**2,axis=1))))
    if not np.isfinite(v).all() or np.linalg.norm(v)>1 or rms>1.2:return None,"motion"
    # Fit residual is diagnostic, not a calibrated covariance. A conservative
    # provisional isotropic sigma is used in replay, including interval error.
    return dict(vx=float(v[0]),vy=float(v[1]),wz=yaw/dt,
                inliers=int(keep.sum()),quality=float(keep.mean()),residual_px=rms,phase_response=float(response),phase_seeded=seed is not None),"ok"
