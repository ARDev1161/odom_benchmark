import unittest

import numpy as np
try:
    import scipy  # Detect a missing optional dependency, not a broken installation.
except ModuleNotFoundError as exc:
    if exc.name != "scipy":
        raise
    scipy = None

if scipy is not None:
    from scipy.spatial.transform import Rotation
    from depth_registration import paired_fit, unproject


@unittest.skipIf(scipy is None, "SciPy is required for the optional D455 replay")
class RegistrationTest(unittest.TestCase):
    def test_stride_and_optical_axes(self):
        p, _ = unproject(np.full((5, 5), 2.), np.diag([80., 80., 1.]), 4)
        np.testing.assert_allclose(p[0], [2.28, -0.1, -0.038])

    def test_single_plane_only_constrains_normal_translation(self):
        grid = np.stack(np.meshgrid(np.linspace(-1, 1, 31), np.linspace(-1, 1, 32)), axis=-1).reshape(-1, 2)
        p = np.column_stack([grid, np.zeros(len(grid))])
        n = np.tile([0., 0., 1.], (len(p), 1))
        t, _, valid = paired_fit((p, n), (p - [0.02, -0.01, 0.025], n))
        np.testing.assert_array_equal(valid[:3], [False, False, True])
        self.assertFalse(valid[5])
        self.assertAlmostEqual(t[2], 0.025, places=8)

    def test_3d_mount_origin_and_sign(self):
        rng = np.random.default_rng(9121)
        n = np.repeat(np.eye(3), 300, axis=0)
        p = rng.uniform(-.8, .8, (900, 3)) + [1.2, 0., 0.]
        p = p * (1 - n) + n * 0.7
        r = Rotation.from_rotvec([0.018, -0.013, 0.007])
        offset = np.array([0.011, -0.016, 0.023])
        t, out, valid = paired_fit((p, n), (r.inv().apply(p - offset), r.inv().apply(n)))
        self.assertTrue(np.all(valid))
        np.testing.assert_allclose(t, offset, atol=1e-5)
        self.assertLess((out.inv() * r).magnitude(), 1e-5)

    def test_empty_cloud_never_claims_motion(self):
        p = np.empty((0, 3))
        _, _, valid = paired_fit((p, p), (p, p))
        self.assertFalse(np.any(valid))
