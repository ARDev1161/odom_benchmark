import unittest
from unittest.mock import patch
from optical_flow import estimate

class CornerRetry(unittest.TestCase):
    def test_original_pass_is_never_recomputed(self):
        with patch("optical_flow._estimate_pair",return_value=({"vx":.2},"ok")) as method:
            self.assertEqual(estimate(None,None,.1,.1,230,corner_retry=True),({"vx":.2},"ok"))
            method.assert_called_once()

    def test_retry_does_not_bypass_a_failed_model_fit(self):
        with patch("optical_flow._estimate_pair",return_value=(None,"nonplanar")) as method:
            self.assertEqual(estimate(None,None,.1,.1,230,corner_retry=True),(None,"nonplanar"))
            method.assert_called_once()
        with patch("optical_flow._estimate_pair",side_effect=[(None,"texture"),(None,"motion")]) as method:
            self.assertEqual(estimate(None,None,.1,.1,230,corner_retry=True),(None,"texture"))
            self.assertEqual(method.call_count,2)

    def test_recovery_is_explicit_and_opt_in(self):
        with patch("optical_flow._estimate_pair",return_value=(None,"tracking")) as method:
            self.assertEqual(estimate(None,None,.1,.1,230),(None,"tracking"))
            method.assert_called_once()
        with patch("optical_flow._estimate_pair",side_effect=[(None,"tracking"),({"vx":.2},"ok")]):
            self.assertEqual(estimate(None,None,.1,.1,230,corner_retry=True),({"vx":.2,"corner_retry":True},"ok"))
