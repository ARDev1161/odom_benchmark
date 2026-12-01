"""Fixed sensor-frame geometry, independent of truth and moving TF.
T_base_sensor maps sensor-coordinate vectors/points into base axes.
Rotation of acceleration does not transport its measurement point to base origin.
"""
import math


def vec(v,n):
    if len(v)!=n or not all(math.isfinite(x) for x in v):
        raise ValueError("invalid vector")
    return tuple(v)


def quat(q):
    q=vec(q,4)
    norm=math.sqrt(sum(x*x for x in q))
    if abs(norm-1)>1e-5:
        raise ValueError("invalid unit quaternion")
    return tuple(x/norm for x in q)


def mul(a,b):
    x,y,z,w=a; X,Y,Z,W=b
    return quat((w*X+x*W+y*Z-z*Y,w*Y-x*Z+y*W+z*X,
                 w*Z+x*Y-y*X+z*W,w*W-x*X-y*Y-z*Z))


def rotation(q):
    x,y,z,w=quat(q)
    return ((1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)),
            (2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)),
            (2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)))


def rotate(q,v):
    v=vec(v,3)
    return tuple(sum(a*b for a,b in zip(row,v)) for row in rotation(q))


def covariance(q,c):
    c=vec(c,9)
    if c[0]==-1:
        return c  # unavailable sentinel, never rotate into a valid covariance
    if not any(c):
        return c  # ROS unknown sentinel
    R=rotation(q)
    return tuple(sum(R[i][k]*c[3*k+l]*R[j][l] for k in range(3) for l in range(3))
                 for i in range(3) for j in range(3))


def compose(a,b):
    p,q=a; P,Q=b
    return tuple(x+y for x,y in zip(p,rotate(q,P))),mul(q,Q)


def same(a,b):
    p,q=a; P,Q=b
    return math.dist(p,P)<1e-8 and abs(abs(sum(x*y for x,y in zip(q,Q)))-1)<1e-8


class FixedTree:
    def __init__(self):
        self.edges={}

    def add(self,parent,child,xyz,q):
        if not parent or not child or parent==child:
            raise ValueError("invalid frame edge")
        value=(vec(xyz,3),quat(q))
        if child in self.edges:
            old_parent,old_value=self.edges[child]
            if old_parent!=parent or not same(value,old_value):
                raise ValueError("conflicting static frame "+child)
        else:
            self.edges[child]=parent,value

    def resolve(self,base,frame):
        path=[]; seen=set(); current=frame
        while current!=base:
            if current in seen:
                raise ValueError("static TF cycle")
            seen.add(current)
            if current not in self.edges:
                raise KeyError("missing static path "+current)
            current,value=self.edges[current]
            path.append(value)
        result=((0.,0.,0.),(0.,0.,0.,1.))
        for value in reversed(path):
            result=compose(result,value)
        return result


def planar_mount(xyz,q,tolerance=1e-5):
    # A planar range scan is usable for SE(2) only when sensor z is aligned
    # with base z. Reject tilted/inverted scans, do not flatten their geometry.
    R=rotation(q)
    if math.dist((R[0][2],R[1][2],R[2][2]),(0.,0.,1.))>tolerance:
        raise ValueError("nonplanar scan mount")
    return xyz[0],xyz[1],math.atan2(R[1][0],R[0][0])


def se2_compose(a,b):
    x,y,h=a; X,Y,H=b
    return x+math.cos(h)*X-math.sin(h)*Y,y+math.sin(h)*X+math.cos(h)*Y,math.atan2(math.sin(h+H),math.cos(h+H))


def se2_inverse(a):
    x,y,h=a
    return -math.cos(h)*x-math.sin(h)*y,math.sin(h)*x-math.cos(h)*y,-h


def scan_delta_to_base(mount,delta):
    """Given T_sensor0_sensor1, return T_base0_base1 by conjugation."""
    return se2_compose(se2_compose(mount,delta),se2_inverse(mount))
