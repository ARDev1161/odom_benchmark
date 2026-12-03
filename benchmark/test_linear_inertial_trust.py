import unittest
from linear_inertial_trust import decisions,NS
def row(t,vote="wheel_change_disagrees",residual=.1,status="change_supported"):
    return dict(stamp_ns=t-10,available_ns=t,status=status,speed_residual=[residual,residual],
                modes={k:dict(vote=vote) for k in ("ahrs","gyro_coast")})
class TrustTest(unittest.TestCase):
    def test_only_corrob_at_availability(self):
        a=row(NS);a["modes"].pop("gyro_coast")
        self.assertEqual(decisions([a]),[])
        self.assertEqual(decisions([row(NS)]),[(NS,"wheel")])
    def test_conflict_clears(self):
        self.assertEqual(decisions([row(NS),row(NS+100,"camera_change_disagrees")]),[(NS,"wheel"),(NS+100,"none")])
    def test_recovery(self):
        r=[row(NS)]+[row(NS+i*100000000,"ambiguous_or_agree",.01) for i in range(1,4)]
        self.assertEqual(decisions(r),[(NS,"wheel"),(NS+300000000,"none")])
    def test_no_refresh_on_ambiguous(self):
        self.assertEqual(decisions([row(NS),row(NS+100,"ambiguous_or_agree")]),[(NS,"wheel")])
if __name__=="__main__":unittest.main()
