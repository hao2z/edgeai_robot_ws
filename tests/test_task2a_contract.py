import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
import numpy as np
from PIL import Image
import yaml
from edgeai_autonomy.task1_artifacts import export_handover
from edgeai_autonomy.task2a_contract import load_handover,target_zones,TargetDwell,MissionProgress


class ContractTests(unittest.TestCase):
    def fixture(self,directory):
        root=Path(directory)
        Image.fromarray(np.array([[0,205],[254,254]],dtype=np.uint8)).save(root/'map.pgm')
        (root/'map.yaml').write_text(yaml.safe_dump(dict(image='map.pgm',resolution=.05,origin=[-1.,-2.,0.],mode='trinary',negate=0,free_thresh=.196,occupied_thresh=.65)))
        target=dict(id=7,type='normal',frame_id='map',position=[3.,4.,.35],normal=[0.,-1.,0.],quaternion_xyzw=[0.,0.,0.,1.])
        export_handover(root,[target],10.,'reachable_viewpoints_exhausted')
        return root,target

    def resign(self,root,name):
        p=root/'handover.json';m=json.loads(p.read_text());m['sha256'][name]=hashlib.sha256((root/name).read_bytes()).hexdigest();p.write_text(json.dumps(m))

    def test_valid_bundle_decodes_map_and_target(self):
        with TemporaryDirectory() as d:
            root,t=self.fixture(d);b=load_handover(root)
            self.assertEqual(b['targets'],[t]);self.assertEqual(b['origin'],[-1.,-2.,0.])
            np.testing.assert_array_equal(b['map_data'],[[0,0],[100,-1]])

    def test_tampered_bytes_rejected(self):
        with TemporaryDirectory() as d:
            root,_=self.fixture(d);(root/'targets.json').write_text('{}')
            with self.assertRaisesRegex(ValueError,'hash mismatch'):load_handover(root)

    def test_incomplete_or_wrong_frame_rejected(self):
        for field,value in [('status','incomplete'),('schema_version',2),('frame_id','world')]:
            with self.subTest(field=field),TemporaryDirectory() as d:
                root,_=self.fixture(d);p=root/'handover.json';m=json.loads(p.read_text());m[field]=value;p.write_text(json.dumps(m))
                with self.assertRaises(ValueError):load_handover(root)

    def test_traversal_in_hash_list_rejected(self):
        with TemporaryDirectory() as d:
            root,_=self.fixture(d);p=root/'handover.json';m=json.loads(p.read_text());m['sha256']['../secret']='0'*64;p.write_text(json.dumps(m))
            with self.assertRaisesRegex(ValueError,'relative local'):load_handover(root)

    def test_unhashed_image_rejected(self):
        with TemporaryDirectory() as d:
            root,_=self.fixture(d);p=root/'handover.json';m=json.loads(p.read_text());del m['sha256']['map.pgm'];p.write_text(json.dumps(m))
            with self.assertRaisesRegex(ValueError,'image must be hashed'):load_handover(root)

    def test_invalid_target_geometry_with_correct_hash_rejected(self):
        with TemporaryDirectory() as d:
            root,_=self.fixture(d);p=root/'targets.json';m=json.loads(p.read_text());m['targets'][0]['normal']=[0,0,1];p.write_text(json.dumps(m));self.resign(root,'targets.json')
            with self.assertRaisesRegex(ValueError,'normal'):load_handover(root)

    def test_rotated_normal_rotates_zones(self):
        target=dict(id=42,type='cooperative',position=[3.,4.,.35],normal=[-1.,0.,0.])
        zones=target_zones(target,dict(normal_offset_m=.4,lateral_offsets_m=[-.3,.3],radius_m=.2))
        np.testing.assert_allclose(zones[0]['center'],[2.6,4.3]);np.testing.assert_allclose(zones[1]['center'],[2.6,3.7])

    def test_zone_count_and_duplicates_rejected(self):
        target=dict(id=42,type='cooperative',position=[3.,4.,.35],normal=[-1.,0.,0.])
        for offsets in [[0],[0,0]]:
            with self.assertRaises(ValueError):target_zones(target,dict(normal_offset_m=.4,lateral_offsets_m=offsets,radius_m=.2))


class DwellTests(unittest.TestCase):
    def robot(self,x,y=0):return dict(x=x,y=y,valid=True,stationary=True)
    def zones(self):return [dict(center=[0,0],radius=.3),dict(center=[1,0],radius=.3)]

    def test_distinct_robots_required_and_continuous_dwell(self):
        dwell=TargetDwell(7,self.zones(),1.)
        self.assertFalse(dwell.update(0,{'one':self.robot(0)}))
        robots={'one':self.robot(0),'two':self.robot(1)}
        for t in [.1,.4,.7,1.]:self.assertFalse(dwell.update(t,robots))
        self.assertTrue(dwell.update(1.1,robots))

    def test_gap_and_robot_replacement_reset(self):
        dwell=TargetDwell(7,self.zones(),1.)
        robots={'one':self.robot(0),'two':self.robot(1)}
        dwell.update(0,robots);dwell.update(.4,robots)
        self.assertFalse(dwell.update(1.1,robots))
        dwell.update(1.4,robots)
        del robots['two'];robots['three']=self.robot(1)
        self.assertFalse(dwell.update(1.7,robots));self.assertEqual(dwell.hold.since,1.7)

    def test_motion_resets_and_safe_mode_requires_all_targets(self):
        dwell=TargetDwell(7,self.zones()[:1],1.)
        robots={'one':self.robot(0)};dwell.update(0,robots)
        robots['one']['stationary']=False;self.assertFalse(dwell.update(.4,robots));self.assertIsNone(dwell.hold.since)
        progress=MissionProgress([7,42]);self.assertFalse(progress.safe_mode)
        progress.complete(7);self.assertFalse(progress.safe_mode)
        with self.assertRaises(ValueError):progress.complete(10)
        progress.complete(42);self.assertTrue(progress.safe_mode)
