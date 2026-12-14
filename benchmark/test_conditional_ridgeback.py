import unittest
from conditional_ridgeback import select, alarms

class ConditionalTest(unittest.TestCase):
    def test_start_is_strictly_later_and_expiry_half_open(self):
        t=1_000_000_000
        p=[(t,t-10,t-1,.03)]
        r=[(t+d+9,t+d,t+d+6,.03) for d in (-1,0,1,199_999_999,200_000_000)]
        kept=select(p,r)
        self.assertEqual([x[3] for x in kept],[None,None,.03,.03,None])
    def test_gap_cannot_become_a_clear_or_continue_run(self):
        a=1_000_000_000
        t=lambda i,r:(a+i*50_000_000+25_000_000,a+i*50_000_000,a+i*50_000_000+24_000_000,r)
        primary=[t(i,.03) for i in range(6)]
        rear=[t(i,.03 if i!=2 else None) for i in range(6)]
        aa,both=alarms([primary,rear],a)
        self.assertTrue(aa)
        self.assertEqual(both,[t(5,.03)[0]])
    def test_crosscheck_requires_same_sign(self):
        p=[(i*50_000_000+25_000_000,i*50_000_000,i*50_000_000+24_000_000,.03) for i in range(3)]
        neg=[(t,a,b,-v) for t,a,b,v in p]
        self.assertFalse(alarms([p,neg],0)[1])
        self.assertEqual(len(alarms([p,p],0)[1]),1)
