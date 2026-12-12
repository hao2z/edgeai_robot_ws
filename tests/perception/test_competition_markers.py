"""Official marker scale, ID/type mapping and active simulation asset contracts."""
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET
import cv2
import numpy as np
import yaml

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/edgeai_perception/scripts'))
from aruco_geometry import detector, estimate


class CompetitionMarkers(unittest.TestCase):
    def test_active_arenas_match_catalogue_without_changing_fast_dwell(self):
        catalogue=yaml.safe_load((ROOT/'src/edgeai_mission/config/competition_targets.yaml').read_text())
        known={t['id']:t for t in catalogue['targets']}
        for name in ('targets.yaml','targets_competition.yaml','targets_rooms.yaml','targets_obstacle_rooms.yaml'):
            config=yaml.safe_load((ROOT/'config/arenas'/name).read_text())
            with self.subTest(arena=name):
                self.assertEqual(config['marker_size_m'],.16)
                for target in config['targets']:
                    self.assertEqual((target['name'],target['type']), (known[target['id']]['name'],known[target['id']]['type']))
                self.assertEqual(config['rescue_rules']['single']['dwell_s'],2.)
                self.assertEqual(config['rescue_rules']['cooperative']['dwell_s'],2.)
        self.assertEqual(catalogue['rescue_rules']['single']['dwell_s'],10.)

    def test_generated_markers_decode_and_have_correct_black_square_size(self):
        assets=ROOT/'src/edgeai_simulation/models'
        for marker in range(1,11):
            with self.subTest(marker=marker):
                image=cv2.imread(str(assets/f'aruco_{marker}/marker.png'),cv2.IMREAD_GRAYSCALE)
                _, ids, _=detector('DICT_4X4_50')(image)
                self.assertEqual(ids.flatten().tolist(),[marker])
                model=ET.parse(assets/f'aruco_{marker}/model.sdf')
                size=model.findtext(".//visual[@name='cell_0_0']/geometry/box/size")
                self.assertAlmostEqual(float(size.split()[1])*6,.16)

    def test_160_mm_pnp_has_correct_metric_scale(self):
        k=np.array([[600.,0,320],[0,600.,240],[0,0,1.]])
        points=np.array([[-.08,.08,0],[.08,.08,0],[.08,-.08,0],[-.08,-.08,0]])
        corners=cv2.projectPoints(points,np.array([0.,.2,0.]),np.array([0.,0.,1.]),k,np.zeros(5))[0]
        result=estimate(corners,.16,k,np.zeros(5),6.,2.5,.15,5.)
        self.assertIsNotNone(result)
        self.assertAlmostEqual(result[2][2],1.,places=4)


if __name__=='__main__':unittest.main()
