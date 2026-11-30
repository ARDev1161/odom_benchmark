import unittest
from routes import catalog,dense_segment
from x500_route_metrics import evaluate
class RouteAcceptance(unittest.TestCase):
    def test_order_and_corridor(self):
        points=catalog()["routes"]["calibration_arena"]["cross_loop"]["points"]
        flight=dict(world="calibration_arena",route="cross_loop",targets=[dict(goal_xy=p) for p in points[1:]])
        truth=[dict(stamp_ns=1,xyz=[0,0,0])]
        for a,b in zip(points,points[1:]):
            for x,y in dense_segment(a,b):
                truth.append(dict(stamp_ns=len(truth)+1,xyz=[x,y,1.5]))
        self.assertTrue(evaluate(truth,flight)["pass_route"])
        self.assertFalse(evaluate(truth[:len(truth)//2],flight)["pass_route"])
        altered=[dict(r,xyz=list(r["xyz"])) for r in truth]
        altered[20]["xyz"][0]+=3
        self.assertFalse(evaluate(altered,flight)["pass_route"])
if __name__=="__main__":unittest.main()
