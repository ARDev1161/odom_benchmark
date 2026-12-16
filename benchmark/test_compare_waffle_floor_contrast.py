import unittest
from compare_waffle_floor_contrast import compare
class Paired(unittest.TestCase):
    def test_observability_and_provenance(self):
        tr=dict(arm='stock',stock_sha256='same',used_sha256='same')
        weak=dict(arm='weak',stock_sha256='same',used_sha256='modified')
        a=dict(arm='stock',seed=71,pairs=750,travel_m=7,native_frame_std_p50=14,source='x')
        b=a|dict(arm='weak',native_frame_std_p50=5)
        xml="<sdf><albedo_map>/runner/one/floor_texture.png</albedo_map></sdf>"
        self.assertTrue(compare(a,b,tr,weak,xml,xml.replace('/one/','/two/'))['contrast_verified'])
        with self.assertRaises(ValueError):
            compare(a,b|dict(native_frame_std_p50=15),tr,weak,xml,xml)
        with self.assertRaises(ValueError):
            compare(a,b,tr,weak,xml,xml.replace('sdf','other'))
