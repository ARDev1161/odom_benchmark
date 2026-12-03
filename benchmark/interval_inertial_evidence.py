"""Interval-average inertial comparison, rather than midpoint delta approximation.

A camera chord measures average velocity in a common level frame. For two
nonoverlapping intervals [a,b], [c,d], the difference between mean velocities
is the integral of acceleration with a trapezoidal temporal weight. Integrate
piecewise linear rotated acceleration exactly against that weight. Orientation
and raw gyro remain shared dependencies; this is not independent IMU voting.
"""
import math
from linear_slip_evidence import bracket,rotate,camera_base,vote

NS=1_000_000_000

def weight(t,a,b,c,d):
    if not a<b<=c<d or not a<=t<=d:raise ValueError("interval weight")
    if t<b:return (t-a)/(b-a)
    if t<=c:return 1.
    return (d-t)/(d-c)

def weighted_delta(rows,a,b,c,d):
    """rows: (stamp, acceleration expressed in common frame), including breaks."""
    if rows[0][0]!=a or rows[-1][0]!=d or not {a,b,c,d}<=set(t for t,_ in rows):
        raise ValueError("weight grid")
    dv=[0.,0.]
    for (t,x),(u,y) in zip(rows,rows[1:]):
        if u<=t:raise ValueError("nonincreasing weight grid")
        l,r=weight(t,a,b,c,d),weight(u,a,b,c,d)
        for k in range(2):
            dv[k]+=(u-t)/NS*((2*l+r)*x[k]+(l+2*r)*y[k])/6
    return tuple(dv)

def common_orientation(data,a,b,c,d):
    # Bind every endpoint/midpoint to the same raw epoch and acquisition
    # bracket. The right bracket is used only at its actual availability.
    t=(a+b)//2;u=(c+d)//2
    grid=sorted({a,b,c,d,t,u})
    rows=[];available=0;epoch=None
    for lo,hi in zip(grid,grid[1:]):
        br=bracket(data,lo,hi,20_000_000,same_epoch=True)
        if br is None:return None
        x,stamp=br
        if epoch is None:epoch=x[0][1][-1]
        if any(v[-1]!=epoch for _,v in x):return None
        available=max(available,stamp)
        rows.extend(x if not rows else x[1:])
    h={rows[0][0]:0.}
    for (lo,x),(hi,y) in zip(rows,rows[1:]):
        h[hi]=h[lo]+.5*(hi-lo)/NS*(x[2]+y[2])
    world=[(stamp,rotate(h[stamp],v[:2])) for stamp,v in rows]
    return h,weighted_delta(world,a,b,c,d),available

def wheel_world_mean(wheel,imu,a,b,origin_yaw,epoch):
    w=bracket(wheel,a,b,100_000_000)
    g=bracket(imu,a,b,20_000_000,same_epoch=True)
    if w is None or g is None or g[0][0][1][-1]!=epoch:return None
    # Merge the two sampling grids and interpolate values on the common
    # interval. No future measurements beyond recorded availability.
    wr,wa=w;gr,ga=g
    grid=sorted({t for t,_ in wr}|{t for t,_ in gr})
    def at(rows,t,index):
        for (lo,x),(hi,y) in zip(rows,rows[1:]):
            if lo<=t<=hi:return x[index]+(y[index]-x[index])*(t-lo)/(hi-lo)
        raise ValueError("interpolation grid")
    yaw=origin_yaw;acc=[0.,0.]
    v=rotate(yaw,(at(wr,a,0),0.))
    for lo,hi in zip(grid,grid[1:]):
        dt=(hi-lo)/NS
        yaw+=.5*dt*(at(gr,lo,2)+at(gr,hi,2))
        z=rotate(yaw,(at(wr,hi,0),0.))
        for k in range(2):acc[k]+=.5*dt*(v[k]+z[k])
        v=z
    return tuple(x*NS/(b-a) for x in acc),max(wa,ga)

def replace_modes(evidence,wheel,imu,pairs,mount):
    """Preserve pair support and speed residuals. Recompute only delta votes."""
    by_end={p["stamp_ns"]:p for p in pairs}
    for row in evidence:
        if row["status"]=="unsupported":continue
        (a,b),(c,d)=row["camera_intervals"]
        p,q=by_end[b],by_end[d]
        row["modes"]={};row["status"]="speed_only"
        cp,cq=camera_base(p,*mount),camera_base(q,*mount)
        for mode,data in imu.items():
            s=common_orientation(data,a,b,c,d)
            if s is None:continue
            h,dv,available=s
            if abs((h[b]-h[a])*NS/(b-a)-p["wz"])>.08 or abs((h[d]-h[c])*NS/(d-c)-q["wz"])>.08:continue
            raw=bracket(data,a,d,20_000_000,same_epoch=True)
            if raw is None:continue
            epoch=raw[0][0][1][-1]
            wp=wheel_world_mean(wheel,data,a,b,h[a],epoch)
            wq=wheel_world_mean(wheel,data,c,d,h[c],epoch)
            if wp is None or wq is None:continue
            x,y=rotate(h[(a+b)//2],cp),rotate(h[(c+d)//2],cq)
            dw=tuple(v-u for u,v in zip(wp[0],wq[0]))
            dc=tuple(v-u for u,v in zip(x,y))
            row["available_ns"]=max(row["available_ns"],available,wp[1],wq[1])
            row["modes"][mode]=dict(wheel_delta=dw,flow_delta=dc,imu_delta=dv,
                wheel_imu=math.dist(dw,dv),flow_imu=math.dist(dc,dv),wheel_flow=math.dist(dw,dc),vote=vote(dw,dc,dv))
        if row["modes"]:row["status"]="change_supported"
    return evidence
