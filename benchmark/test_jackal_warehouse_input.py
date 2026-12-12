import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from jackal_warehouse_input import WarehousePin, verify


class WarehouseInputTest(unittest.TestCase):
    def test_coupled_inputs_and_exact_provenance(self):
        with TemporaryDirectory() as f:
            root = Path(f)
            source = root / "events" / "events.csv"
            source.parent.mkdir()
            recording = root / "recording.json"
            provenance = root / "capture-provenance.json"
            def put(path, value):
                path.write_text(json.dumps(value))
                return hashlib.sha256(path.read_bytes()).hexdigest()
            source_hash = put(source, {"sensors": "example"})
            rec_hash = put(recording, {"robot": "jackal", "seed": 74, "pass": True,
                                       "route_mode": True, "completed": True})
            prov_hash = put(provenance, {"robot": "jackal", "seed": 74, "world": "warehouse",
                                        "route": "serpentine", "source_commit": "capture-head",
                                        "recording_report_sha256": rec_hash})
            met_hash = put(source.with_suffix(".json"), {"robot": "jackal", "seed": 74,
                      "events_sha256": source_hash, "recording_sha256": rec_hash})
            pin = WarehousePin(source_hash, rec_hash, prov_hash, met_hash, "capture-head")
            self.assertIsNone(verify(source, root, pin))
            provenance.write_text("{}")
            with self.assertRaisesRegex(ValueError, "capture-provenance.json digest"):
                verify(source, root, pin)
