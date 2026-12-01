import math
import unittest
from fixed_sensor_geometry import FixedTree,rotate,covariance,planar_mount,scan_delta_to_base
from audit_clearpath_mounts import imu_row

Q=(0,0,math.sqrt(.5),math.sqrt(.5))
I=(0,0,0,1)
class GeometryTests(unittest.TestCase):
    def test_tree(self):
        t=FixedTree()
        t.add("base","chassis",(1,0,0),Q)
        t.add("chassis","imu",(1,0,0),I)
        p,q=t.resolve("base","imu")
        for x,y in zip(p,(1,1,0)):self.assertAlmostEqual(x,y)
        for x,y in zip(rotate(q,(1,0,0)),(0,1,0)):self.assertAlmostEqual(x,y)
        t.add("chassis","imu",(1,0,0),tuple(-x for x in I))
        with self.assertRaises(ValueError):t.add("base","imu",(1,0,0),I)
        with self.assertRaises(KeyError):t.resolve("base","missing")
        t.add("b","a",(0,0,0),I);t.add("a","b",(0,0,0),I)
        with self.assertRaises(ValueError):t.resolve("base","a")
    def test_covariance_and_imu_point(self):
        c=(1,0,0,0,4,0,0,0,9)
        for a,b in zip(covariance(Q,c),(4,0,0,0,1,0,0,0,9)):self.assertAlmostEqual(a,b)
        self.assertEqual(covariance(Q,(0,)*9),(0,)*9)
        self.assertEqual(covariance(Q,(-1,)+(0,)*8),(-1,)+(0,)*8)
        row=imu_row(1,"imu",(1,0,0),(0,0,9.8),c,c,dict(quat_xyzw=Q,xyz=(.2,0,0)))
        self.assertFalse(row["accel_at_base_origin"])
        self.assertEqual(row["measurement_point_xyz_base"],(.2,0,0))
    def test_lidar_lever(self):
        m=planar_mount((1,0,0),I)
        # Rotation of the base by 90 degrees moves an offset sensor (-1,+1).
        for a,b in zip(scan_delta_to_base(m,(-1,1,math.pi/2)),(0,0,math.pi/2)):self.assertAlmostEqual(a,b)
        with self.assertRaises(ValueError):planar_mount((0,0,0),(math.sqrt(.5),0,0,math.sqrt(.5)))
if __name__=="__main__":unittest.main()
