import unittest
from planar_support import mesh, grade, WINDOW
class PlanarTest(unittest.TestCase):
    def test_two_faces_only_removed(self):
        a=mesh('flat').splitlines(); b=mesh('recess').splitlines()
        self.assertEqual(a[:17],b[:17])
        self.assertEqual(a[16],"vn 0 0 1")
        self.assertEqual(len(a),35)
        self.assertEqual(len(b),33)
        self.assertEqual(b,a[:25]+a[27:])
        self.assertTrue(all(float(v.split()[3])==0 for v in a[:16]))
        for face in a[17:] + b[17:]:
            self.assertEqual(len(face.split()),4)
            self.assertTrue(all(c.endswith("//1") for c in face.split()[1:]))
    def test_baseline_required(self):
        good={t:True for t in list(WINDOW)[::20]}
        one={list(WINDOW)[0]:True}
        self.assertFalse(grade(list(WINDOW),one,.02,.02,0)['certified_partial'])
        self.assertFalse(grade(list(WINDOW),good,.02,.02,1)['certified_partial'])
        self.assertFalse(grade(list(WINDOW)[::2],good,.02,.02,0)['certified_partial'])
        self.assertTrue(grade(list(WINDOW)[:20],good,.02,.02,0)['certified_partial'])

    def test_same_single_floor_name(self):
        import tempfile
        from pathlib import Path
        import xml.etree.ElementTree as ET
        from planar_support import world
        raw='<sdf><world><model name="ground_plane"><link><collision name="collision"><geometry><plane/></geometry></collision></link></model></world></sdf>'
        with tempfile.TemporaryDirectory() as d:
            d=Path(d); path=d/'w.sdf'
            for arm in ('flat','recess'):
                path.write_text(raw)
                world(path,arm,d/'ground.obj')
                c,=ET.parse(path).findall('world/model/link/collision')
                self.assertEqual(c.attrib['name'],'collision')
                self.assertEqual(c.findtext('geometry/mesh/uri'),(d/'ground.obj').as_uri())
                self.assertEqual((d/'ground.obj').read_text(),mesh(arm))
