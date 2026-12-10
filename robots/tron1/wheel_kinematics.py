"""Offline TRON1 no-slip hypothesis using only current/past sensor samples."""
import argparse
import json
import math
from pathlib import Path
from wheel_support import SupportProbe, WHEEL_NAMES, records


def add(a,b):
    return tuple(x+y for x,y in zip(a,b))


def mul(a,k):
    return tuple(k*x for x in a)


def dot(a,b):
    return sum(x*y for x,y in zip(a,b))


def cross(a,b):
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])


def norm(a):
    return math.sqrt(dot(a,a))


def unit(a):
    return mul(a,1./norm(a))


def rolling_contact_point(center, axle, up, radius):
    radial=add(up,mul(axle,-dot(axle,up)))
    if norm(radial)<.25:
        return None  # almost vertical axle: no well-conditioned tread point
    return add(center,mul(unit(radial),-radius))


def estimate(point, gyro, joint_velocity):
    # World-fixed point of a round tread on a rigid plane, expressed in body
    # coordinates: v_contact = v_base + omega_base x point + J(q) dq = 0.
    return mul(add(cross(gyro,point),joint_velocity),-1.)


class UpTracker:
    """Causal gravity direction: a short quasi-static start, then gyro only."""
    def __init__(self, g):
        self.g=g
        self.last=None
        self.start=None
        self.sum=(0.,0.,0.)
        self.up=None

    def feed(self, stamp, gyro, accel):
        if self.last is not None and stamp<=self.last:
            raise ValueError("non-monotonic raw sensor timestamp")
        delta=None if self.last is None else (stamp-self.last)*1e-9
        self.last=stamp
        if delta is not None and delta>.020:
            self.start=None
            self.up=None
            self.sum=(0.,0.,0.)
        if self.up is not None:
            # Integrate the state using a causal endpoint angular increment.
            self.up=unit(add(self.up,mul(cross(gyro,self.up),-delta)))
        elif norm(gyro)<=.12 and abs(norm(accel)-self.g)<=.30:
            if self.start is None:
                self.start=stamp
            self.sum=add(self.sum,unit(accel))
            if stamp-self.start>=250_000_000:
                self.up=unit(self.sum)
        else:
            self.start=None
            self.sum=(0.,0.,0.)
        return self.up


def produce(model, rows, names, output):
    import mujoco as mj
    import numpy as np

    g=norm(model.opt.gravity)
    if not math.isfinite(g) or g<1:
        raise ValueError("invalid fixture gravity")
    descriptor=SupportProbe(model)  # validate wheel geometry only; never read its evaluator
    body=model.body("base_Link").id
    imu=model.site("imu")
    if (int(imu.bodyid[0])!=body or not np.array_equal(imu.quat,[1,0,0,0])
            or not np.array_equal(imu.pos,[0,0,0])):
        raise ValueError("IMU pose is not the pinned coincident aligned body frame")
    joints=[model.joint(n) for n in names]
    if len(joints)!=8 or len(set(names))!=8 or any(
            int(j.type[0])!=mj.mjtJoint.mjJNT_HINGE for j in joints):
        raise ValueError("wrong measured articulation list")
    qidx=[int(j.qposadr[0]) for j in joints]
    vidx=[int(j.dofadr[0]) for j in joints]
    wheel_indices=[names.index(n) for n in WHEEL_NAMES]
    data=mj.MjData(model)
    data.qpos[:7]=[0,0,0,1,0,0,0]  # fixed body gauge, NOT a trajectory
    jac=np.zeros((3,model.nv))
    f=UpTracker(g)
    for row in rows:
        q,dq,gyro,accel=(row[k] for k in ("q","dq","gyro","accel"))
        if any(len(x)!=n or not all(map(math.isfinite,x)) for x,n in
               zip((q,dq,gyro,accel),(8,8,3,3))):
            raise ValueError("malformed sensor sample")
        stamp=row["stamp_ns"]
        up=f.feed(stamp,gyro,accel)
        spin=[d["radius_m"]*dq[i] for d,i in zip(descriptor.geometry,wheel_indices)]
        candidate=None
        discrepancy=None
        if up is not None:
            data.qpos[qidx]=q
            mj.mj_kinematics(model,data)
            mj.mj_comPos(model,data)
            guesses=[]
            for geom_id,(_,jid,bid) in descriptor.wheels.items():
                p=rolling_contact_point(data.geom_xpos[geom_id],data.xaxis[jid],up,.127)
                if p is None:
                    break
                mj.mj_jac(model,data,jac,None,np.array(p),bid)
                guesses.append(estimate(p,gyro,jac[:,vidx] @ dq))
            if len(guesses)==2:
                candidate=mul(add(*guesses),.5)
                discrepancy=norm(add(guesses[0],mul(guesses[1],-1)))
        record=dict(stamp_ns=stamp,spin_proxy_xy_m_s=[sum(spin)*.5,0.],
                    articulated_xyz_m_s=candidate,left_right_delta_m_s=discrepancy)
        output.write(json.dumps(record,allow_nan=False)+"\n")


def main():
    from headless import ROBOT_SHA, ROBOT_TYPE, verify_checkout
    import mujoco
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("robot",type=Path)
    p.add_argument("capture",type=Path)
    a=p.parse_args()
    verify_checkout(a.robot,ROBOT_SHA)
    model=mujoco.MjModel.from_xml_path(str((a.robot/"pointfoot"/ROBOT_TYPE/"xml/robot.xml").resolve()))
    names=json.loads((a.capture/"summary.json").read_text())["joint_names"]
    with (a.capture/"sensors.jsonl").open() as inputs, (a.capture/"wheel_kinematics.jsonl").open("w") as out:
        produce(model,records(inputs),names,out)


if __name__=="__main__":
    main()
