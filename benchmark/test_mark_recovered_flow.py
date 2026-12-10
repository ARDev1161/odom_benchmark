import json
from pathlib import Path
import tempfile
import unittest

from mark_recovered_flow import mark


class RecoveryMarkerTest(unittest.TestCase):
    def test_only_recovered_additions_are_tagged(self):
        with tempfile.TemporaryDirectory() as root:
            base, candidate, diag, out = [Path(root) / x for x in ("base", "retry", "diag", "out")]
            header = "stamp_ns,kind,v0,v1\n"
            original = "10,wheel,1,2\n10,flow,0.2,0.3\n20,clock,0,0\n"
            addition = "15,flow,0.1,0.5\n"
            base.write_text(header + original)
            candidate.write_text(header + original.replace("20,clock", addition + "20,clock"))
            diag.write_text(json.dumps(dict(stamp_ns=15, reason="ok", corner_retry=True)) + "\n")
            self.assertEqual(mark(base, candidate, diag, out), 1)
            self.assertEqual(out.read_text(), candidate.read_text().replace("15,flow", "15,flow_recovered"))
            # Mutating an original observation must never be a weighting trial.
            candidate.write_text(candidate.read_text().replace("0.2,0.3", "0.4,0.5"))
            with self.assertRaises(ValueError):
                mark(base, candidate, diag, out)


if __name__ == "__main__":
    unittest.main()
