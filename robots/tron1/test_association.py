import json,math,unittest
import mujoco
import numpy as np
from range_association import MOUNTS,AXES,SENSOR_NAMES,geometry,observe
from passive_range import rotate,dot

PROFILE='association_wall'
def q_for(yaw,pitch):
    return [math.cos(yaw/2)*math.cos(pitch/2),-math.sin(yaw/2)*math.sin(pitch/2),
            math.cos(yaw/2)*math.sin(pitch/2),math.sin(yaw/2)*math.cos(pitch/2)]
def measured(z,pitch,offset=None):
    n,_=geometry(PROFILE)
    angle=math.atan2(n[1],n[0]); q=q_for(angle,math.radians(pitch))
    axes=''.join(f'<site name="{name}" pos="{" ".join(map(str,m))}" zaxis="{" ".join(map(str,a))}"/>'
                 for name,m,a in zip(SENSOR_NAMES,MOUNTS,AXES,strict=True))
    ss=''.join(f'<rangefinder name="{name}" site="{name}"/>' for name in SENSOR_NAMES)
    wall=(f'<geom name="plane" type="box" size=".05 7 1.5" pos="{n[0]*(offset+.05)} {n[1]*(offset+.05)} 1.5" '
          f'euler="0 0 {angle}"/>' if offset is not None else '')
    xml=(f'<mujoco><compiler angle="radian"/><worldbody><geom name="floor" type="plane" size="0 0 .1"/>'
         f'{wall}<body pos="0 0 {z}" quat="{" ".join(map(str,q))}">{axes}</body></worldbody><sensor>{ss}</sensor></mujoco>')
    model=mujoco.MjModel.from_xml_string(xml); data=mujoco.MjData(model); mujoco.mj_forward(model,data)
    distances=[]; names=[]
    for name in SENSOR_NAMES:
        measured=float(data.sensor(name).data[0]); site=data.site(name)
        gid=np.array([-1],dtype=np.int32)
        dist=mujoco.mj_ray(model,data,site.xpos,site.xmat.reshape(3,3)[:,2].copy(),
                           None,True,int(model.site_bodyid[site.id]),gid)
        assert math.isclose(measured,dist,rel_tol=1e-11,abs_tol=1e-11)
        distances.append(measured)
        names.append(mujoco.mj_id2name(model,mujoco.mjtObj.mjOBJ_GEOM,int(gid[0])) if gid[0]>=0 else None)
    return q,distances,names
class Association(unittest.TestCase):
    def test_nominal_wall(self):
        for z in (.7,.9,1.1):
            for p in (-6,0,6):
                q,ds,ns=measured(z,p,3.8)
                self.assertEqual(ns,['plane']*3)
                self.assertAlmostEqual(observe(q,ds,PROFILE,True)[0],0.)
    def test_floor_mimic(self):
        # A held pose makes the two flat rays see the same physical floor.
        counts=[0,0]
        for z in (.7,.9,1.1):
            for p in (30,40,50,55):
                q,ds,ns=measured(z,p)
                self.assertEqual(ns,['floor']*3)
                for i,k in enumerate((False,True)):
                    if observe(q,ds,PROFILE,k)[0] is not None: counts[i]+=1
        self.assertEqual(counts,[12,0])
    def test_parallel_panel_unobservable(self):
        q,ds,ns=measured(.9,0,2.65)
        self.assertEqual(ns,['plane']*3)
        for arm in (False,True):
            self.assertAlmostEqual(observe(q,ds,PROFILE,arm)[0],1.15)
    def test_stale_or_missing_not_reused(self):
        q,ds,_=measured(.9,0,3.8)
        ds[-1]=-1.
        self.assertEqual(observe(q,ds,PROFILE,True),(None,'range'))
        self.assertIsNotNone(observe(q,ds,PROFILE,False)[0])
if __name__=='__main__': unittest.main()
