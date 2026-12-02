import json
import tempfile
import unittest
from pathlib import Path

try:
    import numpy
except ImportError:
    numpy=None

@unittest.skipIf(numpy is None,"numerical evaluator requires NumPy")
class AhrsOnlyEvaluation(unittest.TestCase):
    def test_without_fix_or_gnss_file(self):
        from evaluate_gnss_ahrs import evaluate
        truth=[dict(stamp_ns=i*50_000_000,xyz=[0.,0.,0.],quat_xyzw=[0.,0.,0.,1.]) for i in range(1,8)]
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            (root/"ahrs.jsonl").write_text("".join(json.dumps(dict(row,valid=True))+"\n" for row in truth))
            result=evaluate(root,truth,include_gnss=False)
            self.assertFalse(result["gnss_evaluated"])
            self.assertEqual(result["raw_gnss_matches"],0)
            self.assertIsNone(result["raw_gnss_relative_displacement_rmse_xyz_m"])
            self.assertEqual(result["ahrs_matches"],7)
            self.assertAlmostEqual(result["ahrs_tilt_rmse_rad"],0.)
            self.assertFalse(result["fusion_admitted"])

if __name__=="__main__":unittest.main()
