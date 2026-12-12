import tempfile
import unittest
from pathlib import Path
from subprocess import run
import json
import sys


class GeometryRetryCLI(unittest.TestCase):
    def test_conditions_only_verified_retry_events_and_preserves_event_order(self):
        script = Path(__file__).with_name("gate_waffle_retry.py")
        header = "stamp_ns,kind,v0,v1\n"
        wheel = "4,wheel,0,0\n"
        ordinary = "4,flow,9,9\n"
        clock = "8,clock,0,0\n"
        good = "5,flow,1,0\n"
        bad = "6,flow,2,0\n"
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            (root/"baseline.csv").write_text(header+wheel+ordinary+clock)
            (root/"retry.csv").write_text(header+wheel+ordinary+good+bad+clock)
            diagnostic = [dict(stamp_ns=t, reason="ok", corner_retry=True, inliers=20,
                               inlier_geometry=dict(centered_rms_radius_px=radius,
                               image_center_variance_inflation=inflation))
                          for t, radius, inflation in [(5, 68, 2.2), (6, 100, 3)]]
            path = root/"flow.jsonl"
            path.write_text("".join(json.dumps(x)+"\n" for x in diagnostic))
            cmd = [sys.executable, str(script), "--baseline", str(root/"baseline.csv"),
                   "--candidate", str(root/"retry.csv"), "--diagnostic", str(path),
                   "--output", str(root/"output.csv")]
            r = run(cmd, capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stderr)
            self.assertEqual((root/"output.csv").read_text(), header+wheel+ordinary+good+clock)
            (root/"retry.csv").write_text(header+wheel+good+bad+clock)
            self.assertNotEqual(run(cmd, capture_output=True).returncode, 0)
            path.write_text("")
            (root/"retry.csv").write_text(header+wheel+ordinary+clock)
            self.assertEqual(run(cmd, capture_output=True).returncode, 0)
            self.assertEqual((root/"output.csv").read_text(), header+wheel+ordinary+clock)
