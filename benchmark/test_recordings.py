import json
import tempfile
import unittest
from pathlib import Path
from summarize_recordings import collect
from worlds import NAMES

class RecordingsTests(unittest.TestCase):
    def test_complete_and_fail_closed(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            for name in NAMES:
                p=root/name;p.mkdir()
                (p/"recording.json").write_text(json.dumps({"pass":True,"file_sha256":{"a.mcap":"dummy"}}))
            self.assertEqual(len(collect(root)["recordings"]),4)
            (root/NAMES[0]/"recording.json").write_text('{"pass":false}')
            with self.assertRaises(ValueError):collect(root)
if __name__=="__main__":unittest.main()
