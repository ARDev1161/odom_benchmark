import unittest
import numpy as np
from x500_depth_search_cache import _kernel, _vector_supported, register_depth

@unittest.skipUnless(_vector_supported(), "requires Linux AVX2")
class GatherTest(unittest.TestCase):
    def check(self,x,y,z,depth, coeff,legacy):
        args=(len(x),np.asarray(x,np.float64),np.asarray(y,np.float64),np.asarray(z,np.float32),
              depth.ravel(),depth.shape[1],depth.shape[0],*coeff,legacy)
        err=[np.empty(len(x),np.float64) for _ in range(2)]
        for k,e in zip((_kernel(vector_pixels=True),_kernel(vector_pixels=True,gather_pixels=True)),err): k(*args,e)
        np.testing.assert_array_equal(err[0].view(np.uint64),err[1].view(np.uint64))
    def test_half_pixel_ties_invalid_lanes_and_scalar_tail(self):
        img=np.array([[1.,1.1,1.2,float('nan'),0.,np.inf,-np.inf],
                      [1.2,1.3,1.41,-0.,1.01,1.2,1.03]],np.float32)
        x=[-.5,-.5001,.5,1.5,2.5,3.5,4.5,5.5,6.5,6.50001,np.nan,np.inf,-np.inf,1.0,0.0]
        y=[0]*10+[1,1,1,-np.inf,np.nan]
        self.check(x,y,[1]*len(x),img,(1,0,1,1,0,0),0)
    def test_random_and_nonfinite_both_modes(self):
        r=np.random.default_rng(1467)
        for n in [0,1,3,4,5,99,102,3073]:
            x=r.uniform(-6,6,n);y=r.uniform(-5,5,n);z=r.uniform(.6,9,n)
            d=r.uniform(0,10,(25,39)).astype(np.float32)
            d.ravel()[::7]=float('nan');d.ravel()[::13]=float('inf')
            if n>=5:z[:4]=[0,np.nan,np.inf,-np.inf]
            for legacy in [0,1]:
                self.check(x,y,z,d,(.9238795325,.3826834323,23.,21.2,18.5,12.5),legacy)
    def test_gather_only_valid_in_vector_mode(self):
        with self.assertRaisesRegex(ValueError, "requires vector"):
            _kernel(gather_pixels=True)
        with self.assertRaisesRegex(ValueError, "requires vector"):
            register_depth(None,None,None,gather_pixels=True)
