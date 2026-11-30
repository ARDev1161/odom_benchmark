import unittest
from routes import validate_all,validate_route,catalog
class RouteTests(unittest.TestCase):
    def test_catalog(self):
        r=validate_all();self.assertEqual(len(r),4)
        self.assertEqual(sum(map(len,r.values())),12)
        for world in r.values():
            for x in world.values():self.assertGreaterEqual(x["length_m"],35);self.assertGreaterEqual(x["minimum_obstacle_clearance_m"],1)
    def test_collision(self):
        r=dict(points=[[0,0],[5,3],[9,3],[9,-9],[-9,-9],[0,0]])
        with self.assertRaises(ValueError):validate_route("calibration_arena",r,1)
if __name__=="__main__":unittest.main()
