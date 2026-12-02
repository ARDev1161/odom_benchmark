import csv
import tempfile
import unittest
from pathlib import Path
from replay_camera_consensus import corrupt,common,HEADER,write_camera,camera_quality

class ConsistencyTrial(unittest.TestCase):
    def test_only_selected_channel_and_window(self):
        rows=[[10,"wheel","wheel_twist",0,.2,"",.1],[20,"wheel","wheel_twist",0,.2,"",.1],
              [20,"imu","gyro_z",0,"","",.1],[30,"wheel","wheel_twist",0,.2,"",.1]]
        with tempfile.TemporaryDirectory() as d:
            p,q=Path(d)/"events.csv",Path(d)/"derived.csv"
            with p.open("w",newline="") as f:
                w=csv.writer(f);w.writerow(HEADER);w.writerows(rows)
            self.assertEqual(corrupt(p,q,"wheel_bias",20,30),1)
            with q.open() as f:r=list(csv.DictReader(f))
            self.assertAlmostEqual(float(r[1]["vx"]),.5)
            self.assertEqual([float(r[i]["vx"]) for i in (0,3)],[.2,.2])
            self.assertEqual(r[2]["wz"],"0.1")
            self.assertEqual(corrupt(p,q,"gyro_bias",20,30),1)
            with q.open() as f:r=list(csv.DictReader(f))
            self.assertAlmostEqual(float(r[2]["wz"]),.35)
            self.assertEqual(float(r[1]["vx"]),.2)
            self.assertEqual(corrupt(p,q,"wheel_yaw_bias",20,30),1)
            with q.open() as f:r=list(csv.DictReader(f))
            self.assertAlmostEqual(float(r[1]["wz"]),.35)
            self.assertEqual(float(r[2]["wz"]),.1)
    def test_camera_bias_only_on_requested_interval(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/"camera.csv"
            self.assertEqual(write_camera([(100,50,.1),(200,150,.1)],p,"camera_yaw_bias",100,200),1)
            with p.open() as f:r=list(csv.DictReader(f))
            self.assertAlmostEqual(float(r[0]["wz"]),.35)
            self.assertAlmostEqual(float(r[1]["wz"]),.1)
    def test_common_support_does_not_hide_invalid(self):
        def row(t,x,valid=True):return dict(stamp_ns=t,xyz=[x,0.,0.],quat_xyzw=[0.,0.,0.,1.],valid=valid)
        t=[row(100,0),row(200,1),row(300,2)]
        a=[row(100,0),row(200,2),row(300,100)]
        b=[row(100,0),row(200,1),row(300,0,False)]
        result=common(t,a,b,100,100,None)
        self.assertEqual(result["ticks"],2)
        self.assertAlmostEqual(result["baseline_rmse_m"],2**-.5)
        self.assertEqual(result["candidate_rmse_m"],0.)

if __name__=="__main__":unittest.main()
