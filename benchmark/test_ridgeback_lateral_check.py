import unittest
from ridgeback_lateral_check import windows

class LateralTests(unittest.TestCase):
    def test_signed_windows(self):
        for sign in (-1,1):
            rows=[(i*50_000_000,0.,sign*.15,0.) for i in range(61)]
            w=windows(rows,0,3_000_000_000)
            self.assertEqual(len(w),3)
            for a,b,x,y,h in w:
                self.assertAlmostEqual(x,0.)
                self.assertAlmostEqual(y,sign*.15)
    def test_gap_not_integrated(self):
        rows=[(i*50_000_000,0.,.15,0.) for i in range(80) if not 18<=i<=35]
        w=windows(rows,0,4_000_000_000)
        self.assertTrue(w)
        self.assertTrue(all(b-a<=1_050_000_000 and a>=36*50_000_000 for a,b,*_ in w))
if __name__=="__main__":unittest.main()
