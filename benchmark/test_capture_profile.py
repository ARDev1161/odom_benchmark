import tempfile
import unittest
from pathlib import Path
from capture_profile import evidence

class ProfileTest(unittest.TestCase):
    def test_variant_identity(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            meta=dict(counts={"/down_flow/image":100},frames={"/down_flow/image":["down_flow"]})
            (root/"world.sdf").write_text("""<sdf><world name="office"><model name="turtlebot3_waffle_pi"><link><sensor name="down_flow" type="camera"><topic>down_flow/image</topic></sensor></link></model><model name="flow_full_texture"><link><visual><material><pbr><metal><albedo_map>/tmp/floor_texture.png</albedo_map></metal></pbr></material></visual></link></model></world></sdf>""")
            (root/"floor_texture.png").write_bytes(b"fixture")
            h=evidence(root,meta,"turtlebot3","downward_camera","office")
            self.assertEqual(set(h),{"world.sdf","floor_texture.png"})
            with self.assertRaisesRegex(ValueError,"mislabeled"):evidence(root,meta,"turtlebot3","nominal","office")
            with self.assertRaisesRegex(ValueError,"world identity"):evidence(root,meta,"turtlebot3","downward_camera","warehouse")
            (root/"floor_texture.png").write_bytes(b"changed")
            self.assertNotEqual(h,evidence(root,meta,"turtlebot3","downward_camera","office"))
    def test_missing_stream(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            self.assertEqual(evidence(root,{},"turtlebot3","nominal","office"),{})
            with self.assertRaisesRegex(ValueError,"stream missing"):evidence(root,{},"turtlebot3","downward_camera","office")
            with self.assertRaisesRegex(ValueError,"stream missing"):evidence(root,{"counts":{"/down_flow/image":100}},"jackal","downward_camera","office")

if __name__=="__main__":unittest.main()
