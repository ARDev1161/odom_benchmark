import math
import unittest
import numpy as np
from rf2o_geometry_quality import metrics,residuals
from evaluate_rf2o_quality import auc

class GeometryTests(unittest.TestCase):
    def test_single_wall(self):
        n=181;g=(n,-math.pi/4,math.pi/2/(n-1),math.pi/4,.05,20.)
        theta=np.linspace(g[1],g[3],n);r=2/np.cos(theta)
        m=metrics(g,r)
        self.assertGreater(m["normal_fraction"],.95)
        self.assertLess(m["translation_condition_ratio"],1e-10)
    def test_circle(self):
        n=361;g=(n,-math.pi,2*math.pi/(n-1),math.pi,.05,20.)
        r=np.full(n,2.)
        m=metrics(g,r)
        self.assertGreater(m["translation_condition_ratio"],.95)
        self.assertLess(m["se2_condition_ratio"],1e-10)
        z=residuals(g,r,g,r,(0,0,0))
        self.assertGreater(z["registration_support"],.98)
        self.assertLess(z["registration_p90_m"],1e-10)
    def test_wall_residual(self):
        n=181;g=(n,-math.pi/4,math.pi/2/(n-1),math.pi/4,.05,20.)
        theta=np.linspace(g[1],g[3],n);r=2/np.cos(theta)
        z=residuals(g,r,g,r,(.3,0,0))
        self.assertAlmostEqual(z["registration_median_m"],.3,places=6)
    def test_empty(self):
        g=(100,-1.,.02,.98,.05,20.)
        r=np.zeros(100)
        self.assertIsNone(metrics(g,r)["se2_min_eigen"])
        self.assertIsNone(residuals(g,r,g,r,(0,0,0))["registration_p90_m"])
    def test_auc(self):
        self.assertEqual(auc([0,1],[2,3]),1.)
        self.assertEqual(auc([2,3],[0,1]),0.)
        self.assertEqual(auc([1],[1]),.5)
        self.assertIsNone(auc([],[1]))
if __name__=="__main__":unittest.main()
