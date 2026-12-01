"""Synthetic integrity fixtures only; no simulated motion or estimator claim."""
import json
import tempfile
import unittest
from pathlib import Path
from capture_acceptance import audit, sha
from matrix import stable_id
from route_matrix import build
from routes import catalog


class AcceptanceTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.plan = build(catalog(), 2)
        self.catalog_hash = sha(Path(__file__).with_name("routes.json"))
        self.a = next(c for c in self.plan["recordings"] if c["robot"] == "jackal" and c["seed"] == 0)
        self.b = next(c for c in self.plan["recordings"] if c["robot"] == "jackal" and c["seed"] == 1 and c["world"] == self.a["world"] and c["route"] == self.a["route"])

    def write(self, root, name, obj):
        (root / name).write_text(json.dumps(obj))

    def fixture(self, name, cell, bag=b"fixture only", commit="a"*40):
        root = self.root / name
        (root / "sensors").mkdir(parents=True)
        for file, payload in (("sensors/metadata.yaml", b"fixture"),
                              ("sensors/0.mcap", bag), ("truth.jsonl", b"fixture")):
            (root / file).write_bytes(payload)
        hashes = {str(f.relative_to(root)): sha(f) for f in root.rglob("*") if f.is_file()}
        m = dict(pass_=True, seed=cell["seed"], robot=cell["robot"],
                 completed=True, route_mode=True, file_sha256=hashes)
        m["pass"] = m.pop("pass_")
        if cell["robot"] == "x500":
            m.update(flight=dict(success=True, **{k: cell[k] for k in ("seed", "world", "route")}),
                     transport=dict(continuous_imu_pass=True), route_metrics=dict(pass_route=True))
            self.write(root, "route-metrics.json", m["route_metrics"])
        else:
            self.write(root, "route-result.json", dict(success=True, world=cell["world"], route=cell["route"]))
        self.write(root, "recording.json", m)
        p = {k: cell[k] for k in ("robot", "profile", "world", "route", "seed", "route_revision")}
        p.update(schema=1, route_catalog_sha256=self.catalog_hash, source_commit=commit,
                 github_run_id="123", github_run_attempt="1",
                 recording_report_sha256=sha(root / "recording.json"), recorded_file_sha256=hashes)
        self.write(root, "capture-provenance.json", p)
        return root

    def report(self, *roots, cells=None):
        return audit(roots, dict(recordings=cells or [self.a, self.b]), self.catalog_hash)

    def test_partial_and_complete(self):
        a = self.fixture("a", self.a)
        r = self.report(a)
        self.assertEqual(r["accepted"], 1)
        self.assertEqual(r["missing_dataset_ids"], [self.b["dataset_id"]])
        b = self.fixture("b", self.b, b"different")
        r = self.report(a, b)
        self.assertTrue(r["coverage_complete"])
        self.assertTrue(r["homogeneous_source_revision"])
        self.assertEqual(r["estimator_acceptance"], "not_assessed")

    def test_tamper_and_wrong_route(self):
        a = self.fixture("a", self.a)
        (a / "sensors/0.mcap").write_bytes(b"changed")
        self.assertIn("capture hash mismatch", self.report(a)["rejected"][0]["reason"])
        b = self.fixture("b", self.b)
        self.write(b, "route-result.json", dict(success=True, world="wrong", route=self.b["route"]))
        self.assertIn("ground route identity", self.report(b)["rejected"][0]["reason"])

    def test_duplicates_and_reused_bag(self):
        a = self.fixture("a", self.a)
        a2 = self.fixture("a2", self.a, b"different")
        self.assertEqual(self.report(a, a2)["duplicate_cells"], [self.a["dataset_id"]])
        b = self.fixture("b", self.b)
        r = self.report(a, b)
        self.assertEqual(r["accepted"], 0)
        self.assertEqual(set(r["reused_sensor_bag_cells"]), {self.a["dataset_id"], self.b["dataset_id"]})

    def test_untracked_bag_and_mixed_revision(self):
        a = self.fixture("a", self.a)
        b = self.fixture("b", self.b, b"different", commit="b"*40)
        r = self.report(a, b)
        self.assertTrue(r["coverage_complete"])
        self.assertFalse(r["homogeneous_source_revision"])
        (a / "sensors/extra.mcap").write_bytes(b"extra")
        self.assertIn("bag inventory mismatch", self.report(a)["rejected"][0]["reason"])

    def test_flight_continuity_required(self):
        cell = next(c for c in self.plan["recordings"] if c["robot"] == "x500")
        root = self.fixture("flight", cell)
        self.assertTrue(self.report(root, cells=[cell])["coverage_complete"])
        m = json.loads((root / "recording.json").read_text())
        m["transport"]["continuous_imu_pass"] = False
        self.write(root, "recording.json", m)
        p = json.loads((root / "capture-provenance.json").read_text())
        p["recording_report_sha256"] = sha(root / "recording.json")
        self.write(root, "capture-provenance.json", p)
        self.assertIn("X500 IMU continuity", self.report(root, cells=[cell])["rejected"][0]["reason"])


if __name__ == "__main__":
    unittest.main()
