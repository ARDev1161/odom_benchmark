"""Synthetic evaluator contract, not a BeerBot simulation."""
import json
import math
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from shared_heading_replay import audit


class SharedHeadingReplayTest(unittest.TestCase):
    def test_cli_separates_speed_from_heading_on_joint_support(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            def write(name, rows):
                path = root / name
                path.write_text("".join(json.dumps(r) + "\n" for r in rows))
                return path

            def rows(vx, heading, omit=()):
                for sec in range(7):
                    if sec not in omit:
                        yield dict(stamp_ns=sec * 10**9, vx=vx, vy=0,
                                   yaw_rad=heading, valid=True)

            truth = write("gt", (dict(stamp_ns=s * 10**9,
                                       xyz=[s, 0, 0], quat_xyzw=[0, 0, 0, 1])
                                 for s in range(7)))
            heading = write("heading", rows(1, math.pi / 2))
            speed = write("speed", rows(2, 0, omit=(3,)))
            result = subprocess.run(
                [sys.executable, Path(__file__).with_name("shared_heading_replay.py"),
                 "--truth", truth, "--estimate", f"heading={heading}",
                 "--estimate", f"speed={speed}", "--max-gap-ns", str(10**9)],
                capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            report = json.loads(result.stdout)
            self.assertEqual(report["common_intervals"], 4)
            self.assertEqual(report["segment_count"], 2)
            self.assertAlmostEqual(report["support_fraction"], 4/6)
            self.assertEqual(report["modes"]["speed"]["max_valid_gap_ns"], 2*10**9)
            self.assertAlmostEqual(report["modes"]["heading"]["shared_heading_rmse_m"], 0)
            self.assertAlmostEqual(report["modes"]["heading"]["own_heading_rmse_m"], math.sqrt(5))
            self.assertAlmostEqual(report["modes"]["speed"]["shared_heading_rmse_m"], math.sqrt(2.5))
            self.assertAlmostEqual(report["modes"]["speed"]["distance_error_m"], 4)

    def test_curved_route_and_an_off_grid_invalid_tick(self):
        quarter_turn = [0, 0, math.sqrt(.5), math.sqrt(.5)]
        truth = [dict(stamp_ns=0, xyz=[0, 0, 0], quat_xyzw=[0, 0, 0, 1]),
                 dict(stamp_ns=10**9, xyz=[.5, .5, 0], quat_xyzw=quarter_turn),
                 dict(stamp_ns=2*10**9, xyz=[.5, 1.5, 0], quat_xyzw=quarter_turn)]
        twists = [dict(stamp_ns=r["stamp_ns"], vx=1, vy=0, yaw_rad=0, valid=True)
                  for r in truth]
        result = audit(truth, {"one": twists, "two": twists}, 10**9)
        self.assertAlmostEqual(result["modes"]["one"]["shared_heading_rmse_m"], 0.)
        self.assertGreater(result["modes"]["one"]["own_heading_rmse_m"], .7)
        result = audit(truth, {"one": twists, "two": [twists[0],
                       dict(stamp_ns=5*10**8, valid=False), *twists[1:]]}, 10**9)
        self.assertEqual(result["common_intervals"], 1)
        self.assertAlmostEqual(result["modes"]["one"]["forward_error_m"], 0.)
