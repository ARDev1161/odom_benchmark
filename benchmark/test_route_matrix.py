import unittest
from route_matrix import build
from routes import catalog
class RouteMatrixTests(unittest.TestCase):
    def test_nominal(self):
        p=build(catalog(),5)
        self.assertEqual(len(p["recordings"]),240)
        self.assertEqual(len({r["dataset_id"] for r in p["recordings"]}),240)
        self.assertEqual(len({(r["robot"],r["world"],r["route"]) for r in p["recordings"]}),48)
        self.assertEqual(p,build(catalog(),5))
        self.assertEqual(p["status"],"planned_only")
        self.assertEqual(len({e["evaluation_id"] for e in p["evaluations"]}),len(p["evaluations"]))
    def test_variants_and_sources(self):
        p=build(catalog(),5,variants=True)
        self.assertEqual(len(p["recordings"]),300)
        for r in p["recordings"]:
            if r["robot"]=="jackal":
                e=[e for e in p["evaluations"] if e["dataset_id"]==r["dataset_id"]]
                self.assertTrue(all("imu_b" not in x["enabled"] for x in e))
        self.assertTrue(all(e["compatibility"]=="pending_explicit_backend_validation" for e in p["evaluations"]))
    def test_deferred_gnss_preserves_capture_identity(self):
        active=build(catalog(),5,variants=True)
        historical=build(catalog(),5,variants=True,include_deferred=True)
        self.assertEqual(active["recordings"],historical["recordings"])
        self.assertEqual(active["deferred_physical_sources"],["gnss"])
        self.assertEqual(len(active["evaluations"]),3000)
        self.assertEqual(len(historical["evaluations"]),3600)
        self.assertTrue(all("gnss" not in e["physical_enabled"] and "gnss" not in e["enabled"] for e in active["evaluations"]))
        self.assertTrue(any("gnss" in e["enabled"] for e in historical["evaluations"]))
        for r in active["recordings"]:
            if r["robot"]=="x500":
                masks=[e["enabled"] for e in active["evaluations"] if e["dataset_id"]==r["dataset_id"]]
                self.assertCountEqual(masks,[[],["imu"]])
    def test_route_revision(self):
        c=catalog();a=build(c,1)
        c["routes"]["office"]["rooms"]["points"][1][1]+=.1
        b=build(c,1)
        self.assertEqual(len({r["dataset_id"] for r in a["recordings"]}-{r["dataset_id"] for r in b["recordings"]}),4)
if __name__=="__main__":unittest.main()
