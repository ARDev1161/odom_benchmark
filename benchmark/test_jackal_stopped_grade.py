import math
import unittest

from jackal_longitudinal_course import approach, DURATION, SEED
import audit_jackal_course_capture as audit


def trace(pitch=6., drift=0., accelerate=True):
    y=math.radians(pitch)/2
    def sample(t):
        x = 2.+drift*(t-7.9)
        if t>=12:
            x += .14*(t-12)**2 if accelerate else .1*(t-12)
        return {"stamp_ns": round(t*1e9), "xyz":[x, 0, 0],
                "quat_xyzw":[0, math.sin(y), 0, math.cos(y)]}
    return [sample(i*.02) for i in range(395,676)]


class StoppedGradeTest(unittest.TestCase):
    def test_seed_and_long_pause(self):
        self.assertEqual(SEED,87)
        self.assertGreaterEqual(DURATION,15.5)
        self.assertTrue(all(approach(i/100)==0 for i in range(760,1201)))
        self.assertGreater(approach(13),.2)

    def test_distinguish_stationary_grade_from_false_controls(self):
        self.assertTrue(hasattr(audit,"accepts_stop"),"missing sustained standstill truth gate")
        accepts_stop = audit.accepts_stop
        self.assertTrue(accepts_stop("downhill",0.,trace(),0)[0])
        self.assertTrue(accepts_stop("flat",0.,trace(pitch=0),0)[0])
        for rows in (trace(pitch=0),trace(drift=.02),trace(accelerate=False)):
            self.assertFalse(accepts_stop("downhill",0.,rows,0)[0])
        with self.assertRaises(ValueError):
            accepts_stop("downhill",0.,trace()[::5],0)
