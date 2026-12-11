import unittest
from imu_impact import Sample, Wheel, detect, fixtures, score

class OfflineImpact(unittest.TestCase):
    def test_fixture_detection_and_stationary_push(self):
        data = fixtures()
        for name in ("front_impact","side_impact","stationary_push"):
            imu, wheels, label = data[name]
            for mode in ("imu_only","imu_wheels"):
                event, = detect(imu, wheels, mode)
                self.assertEqual(event.label,"probable_impact")
                self.assertGreater(sum(a*b for a,b in zip(event.delta_v,label.direction)),0)

    def test_ground_anomalies_and_normal_braking(self):
        data = fixtures()
        for name in ("bump","pothole","mixed_curb","braking"):
            imu,wheels,_ = data[name]
            event, = detect(imu,wheels,"imu_wheels")
            self.assertEqual(event.label,{"bump":"terrain","pothole":"terrain","mixed_curb":"uncertain","braking":"braking"}[name])
        i,w,_=data["braking"]
        self.assertEqual(detect(i,w,"imu_only")[0].label,"probable_impact")

    def test_damaged_inputs_are_not_confident(self):
        i,w,_=fixtures()["front_impact"]
        for kwargs in ({"clipped":True},{"gravity":None}):
            damaged=[Sample(x.t,x.force,kwargs.get("gravity",x.gravity),kwargs.get("clipped",x.clipped)) for x in i]
            self.assertFalse(any(e.label=="probable_impact" for e in detect(damaged,w,"imu_wheels")))
        self.assertEqual(detect(i,[],"imu_wheels")[0].label,"uncertain")
        self.assertFalse(detect(list(reversed(i)),w,"imu_only"))
        gap=[x for x in i if not .252<x.t<.282]
        self.assertFalse(any(e.label=="probable_impact" for e in detect(gap,w,"imu_wheels")))

    def test_bench_and_direction_metric(self):
        rows=score(fixtures())
        self.assertEqual(rows["imu_wheels"]["missed_impacts"],0)
        self.assertEqual(rows["imu_wheels"]["false_impacts"],0)
        self.assertGreater(rows["imu_only"]["false_impacts"],0)
        self.assertLess(rows["imu_wheels"]["direction_error_max_deg"],0.01)
        self.assertGreater(rows["imu_wheels"]["delay_max_ms"],0)

if __name__=="__main__": unittest.main()
