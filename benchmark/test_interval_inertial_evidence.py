import unittest
from interval_inertial_evidence import weighted_delta,common_orientation,NS
from linear_slip_evidence import series

class IntervalEvidenceTest(unittest.TestCase):
    def test_constant_acceleration(self):
        a,b,c,d=NS,NS+40_000_000,NS+80_000_000,NS+140_000_000
        dv=weighted_delta([(t,(2.,-1.)) for t in (a,b,c,d)],a,b,c,d)
        self.assertAlmostEqual(dv[0],.18);self.assertAlmostEqual(dv[1],-.09)
    def test_acceleration_in_first_half_not_discarded(self):
        a,b,c,d=NS,NS+40_000_000,NS+80_000_000,NS+120_000_000
        dv=weighted_delta([(a,(2.,0.)),(a+20_000_000,(0.,0.)),(b,(0.,0.)),(c,(0.,0.)),(d,(0.,0.))],a,b,c,d)
        self.assertAlmostEqual(dv[0],.006666666666666667)
    def test_common_orientation_and_availability(self):
        a=NS;b=a+40_000_000;c=b+20_000_000;d=c+40_000_000
        samples=series([(t,(1.,0.,0.,1.)) for t in range(a-5_000_000,d+10_000_000,10_000_000)])
        h,dv,available=common_orientation(samples,a,b,c,d)
        self.assertAlmostEqual(dv[0],.06)
        self.assertEqual(available,d+5_000_000)
        self.assertEqual(h[d],0.)
    def test_epoch_boundary(self):
        a=NS;b=a+40_000_000;c=b+20_000_000;d=c+40_000_000
        samples=series([(t,(1.,0.,0.,float(t>=c))) for t in range(a,d+1,10_000_000)])
        self.assertIsNone(common_orientation(samples,a,b,c,d))
if __name__=="__main__":unittest.main()
