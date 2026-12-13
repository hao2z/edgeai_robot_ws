import json
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

from edgeai_autonomy.stage2_benchmark import (
    capture_team_assignments, coordinator_options, digest, import_team_handover, load_assignments, world_for_speed,
)
from edgeai_autonomy.task2a_contract import load_handover


class MatchedRunInputsTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.directory = Path(tmp.name)
        handover = self.directory/'handover.json'
        handover.write_text('{"saved":"test"}')
        self.bundle = dict(directory=self.directory,
                           targets=[dict(id=2,type='cooperative'),dict(id=6,type='normal')])
        self.packet = dict(schema_version=1, session='test-only', handover_sha256=digest(handover),
                           assignments=[dict(assignment_id='pair',marker_id=2,robots=['robot_3','robot_1']),
                                        dict(assignment_id='single',marker_id=6,robots=['robot_2'])])
        self.path = self.directory/'assignments.json'
        self.allowed = ['robot_1','robot_2','robot_3']

    def load(self):
        self.path.write_text(json.dumps(self.packet))
        return load_assignments(self.path,self.bundle,self.allowed)

    def test_exact_team_order_is_preserved(self):
        session,jobs = self.load()
        self.assertEqual(session,'test-only')
        self.assertEqual([j.marker_id for j in jobs],[2,6])
        self.assertEqual(jobs[0].robots,('robot_3','robot_1'))

    def test_standby_and_duplicate_membership_rejected(self):
        for members in [['robot_3','robot_4'],['robot_3','robot_3']]:
            self.packet['assignments'][0]['robots'] = members
            with self.assertRaises(ValueError):
                self.load()

    def test_capture_is_bound_to_frozen_input(self):
        (self.directory/'handover.json').write_text('{"saved":"changed"}')
        with self.assertRaises(ValueError):
            self.load()

    def test_coordinator_options_keep_team_and_stage2_hold(self):
        _, jobs = self.load()
        a,b = coordinator_options(jobs)['tasks']
        self.assertEqual(a['robots'], ['robot3','robot1'])
        self.assertEqual(a['required_robots'], a['robots'])
        self.assertEqual((a['robot_count'],a['dwell_s']), (2,10.))
        self.assertEqual((b['kind'],b['dwell_s']), ('single',10.))
        self.assertEqual(b['requires_success'],['target_2'])

    def test_external_world_only_changes_requested_speed(self):
        source, copy = self.directory/'source.sdf', self.directory/'copy.sdf'
        source.write_text('<sdf><world name="empty"><physics><real_time_factor>1.0</real_time_factor>'
                          '<max_step_size>0.01</max_step_size></physics><model name="wall"/></world></sdf>')
        world_for_speed(source,copy,2.)
        original = ET.parse(source).getroot()
        revised = ET.parse(copy).getroot()
        self.assertEqual(revised.findtext('world/physics/real_time_factor'),'2.0')
        revised.find('world/physics/real_time_factor').text = '1.0'
        self.assertEqual(ET.tostring(original),ET.tostring(revised))

    def test_native_r1_frozen_map_and_single_marker_import(self):
        source = self.directory/'native'
        source.mkdir()
        (source/'cooperative-map.pgm').write_bytes(b'P5\n2 1\n255\n\xff\x00')
        (source/'cooperative-map.yaml').write_text(
            'image: cooperative-map.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n'
            'negate: 0\nfree_thresh: 0.196\noccupied_thresh: 0.65\n')
        (source/'handover-targets.json').write_text(json.dumps(dict(
            schema_version=1, frame_id='map', stamp_ns=10**9, map_binding={'finalized': True},
            targets=[dict(id=4, type='single', frame_id='map', confirmed=True,
                          position=[1, 2, .35], orientation=[.5, .5, .5, .5])])))
        output = import_team_handover(source, self.directory/'converted')
        bundle = load_handover(output)
        target, = bundle['targets']
        self.assertEqual((target['type'], target['position'], target['normal']),
                         ('normal', [1, 2, .35], [1., 0., 0.]))
        self.assertEqual(digest(output/'cooperative-map.pgm'), digest(source/'cooperative-map.pgm'))

    def test_native_replay_requires_recorded_ten_second_holds(self):
        successes = []
        for marker, names in [(6, ['robot2']), (2, ['robot3', 'robot1'])]:
            successes.append(dict(success=True, success_evidence=dict(
                target_id=marker, dwell_s=10., robots=[{'robot': name} for name in names])))
        result = dict(rescue_results=[dict(task='fleet_rescue', stage='2A', success=True,
                                          task_result={'target_results': successes})])
        packet = capture_team_assignments(result, self.bundle, 'native', self.allowed)
        self.assertEqual([r['marker_id'] for r in packet['assignments']], [6, 2])
        self.assertEqual(packet['assignments'][1]['robots'], ['robot_3', 'robot_1'])
        successes[1]['success_evidence']['dwell_s'] = 2.
        with self.assertRaisesRegex(ValueError, 'different dwell'):
            capture_team_assignments(result, self.bundle, 'native', self.allowed)
