import unittest
import xml.etree.ElementTree as ET
from terrain_support import world, height, terrains, qualifying
from test_partial_support import frame
from contact_capture import floor_points

EMPTY='<sdf><world name="empty"><model name="ground_plane"><static>true</static><link name="link"><collision name="collision"><geometry><plane><normal>0 0 1</normal></plane></geometry></collision><visual name="visual"/></link></model></world></sdf>'

class TerrainTest(unittest.TestCase):
    def test_no_hidden_flat_floor_in_either_arm(self):
        for mode in ('flat','recess'):
            xml=ET.fromstring(world(EMPTY,mode))
            cols=xml.findall('world/model/link/collision')
            self.assertEqual({x.get('name') for x in cols},set(terrains(mode)))
            for c in cols:
                center=list(map(float,c.findtext('pose').split()))
                size=list(map(float,c.findtext('geometry/box/size').split()))
                self.assertAlmostEqual(center[2]+size[2]/2,terrains(mode)[c.get('name')][-1])
            self.assertEqual(len(xml.findall('.//plane')),0)

    def test_frozen_single_foot_fixture(self):
        self.assertEqual(terrains('flat')['collision'],(-.27,-.19,.30,.38,0.))
        self.assertEqual(terrains('recess')['collision'],(-.27,-.19,.30,.38,-.045))
        self.assertEqual(height([.30,.35,.013], 'recess'), 0.)
        self.assertEqual(height([-.23,.34,.013], 'recess'), -.045)

    def test_edge_is_never_proof(self):
        self.assertEqual(height([-.23,.34,.013],'recess'),-.045)
        self.assertEqual(height([-.23,.34,.013],'flat'),0)
        self.assertIsNone(height([-.265,.34,.013],'recess'))
        self.assertEqual(height([-.12,.35,.013],'recess'),0)
        self.assertIsNone(height([], 'recess'))

    def test_keep_native_names_exact_and_bounded(self):
        foot='Hexapod_Robot::leg_l1_foot::leg_l1_foot_collision_collision'
        good='ground_plane::link::terrain_north'
        bad='ground_plane::unrelated::terrain_north'
        self.assertEqual(floor_points('leg_l1',[(foot,good,2),(foot,bad,3)],terrain=True),2)
        self.assertEqual(floor_points('leg_l1',[(foot,good,2)]),0)

    def test_probe_requires_physical_gap_and_remaining_support(self):
        a,b=frame(),frame(('leg_l2',))
        for f in a.values():f.update(terrain_pos=[-.23,.34,.013])
        for f in b.values():f.update(terrain_pos=[-.23,.34,.013])
        b['leg_l2']['terrain_pos']=[-.12,.35,.013]
        self.assertEqual(qualifying(a,b), ('partial',['leg_l1']))
        b['leg_l1']['terrain_pos']=[-.27,.34,.013]
        self.assertEqual(qualifying(a,b), ('edge_or_open',[]))
        b['leg_l2']['floor_force_world_n']=[[0,0,.1]]
        self.assertEqual(qualifying(a,b), ('no_support',[]))
