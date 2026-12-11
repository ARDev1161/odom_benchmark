"""Metric floor optical flow, using only image pairs and fixed camera calibration.
Flat, level ground and constant calibrated height are explicit pilot assumptions.
No IMU compensation: independent yaw fit from images. Non-overlapping pairs.
"""
import math
import cv2
import numpy as np

def inlier_geometry(points):
    """Similarity-fit design metrics from final source inliers, in image-centered pixels."""
    centroid = points.mean(axis=0)
    centered = points - centroid
    variance = np.linalg.eigvalsh(centered.T @ centered / len(points))
    radial_variance = float(variance.sum())
    return dict(
        centered_rms_radius_px=math.sqrt(radial_variance),
        minor_major_variance_ratio=float(max(0., variance[0]) / variance[1]) if variance[1] > 0 else None,
        image_center_variance_inflation=float(1 + centroid @ centroid / radial_variance)
        if radial_variance > 0 else None,
    )


def estimate(a,b,dt,height,focal,*,corner_retry=False,geometry=False):
    measured,reason=_estimate_pair(a,b,dt,height,focal,.015,7,120,geometry=geometry)
    if corner_retry and measured is None and reason in {"texture","tracking","coverage"}:
        # Retry only corner support, not the geometric/residual safety gates.
        recovered,_=_estimate_pair(a,b,dt,height,focal,.008,5,170,geometry=geometry)
        if recovered is not None:
            return dict(recovered, corner_retry=True),"ok"
    return measured,reason


def _estimate_pair(a,b,dt,height,focal,quality_level,min_distance,max_corners,*,geometry=False):
    if a.shape!=b.shape or a.ndim!=2 or not .025<=dt<=.15:
        return None,"shape_or_time"
    if not (height>0 and focal>0):
        return None,"calibration"
    p=cv2.goodFeaturesToTrack(a,max_corners,quality_level,min_distance,blockSize=5)
    if p is None or len(p)<12:return None,"texture"
    q,st,_=cv2.calcOpticalFlowPyrLK(a,b,p,None,winSize=(21,21),maxLevel=3)
    if q is None:return None,"tracking"
    back,sb,_=cv2.calcOpticalFlowPyrLK(b,a,q,None,winSize=(21,21),maxLevel=3)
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
    result = dict(vx=float(v[0]),vy=float(v[1]),wz=yaw/dt,
                  inliers=int(keep.sum()),quality=float(keep.mean()),residual_px=rms)
    if geometry:
        result["inlier_geometry"] = inlier_geometry(p[keep])
    return result,"ok"
