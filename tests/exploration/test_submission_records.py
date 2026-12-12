import csv
import io
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import sys
import tempfile
import time
from types import SimpleNamespace
import unittest
import zipfile

import yaml


ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'scripts/remote'), str(ROOT / 'src/edgeai_mission/scripts')]

from export_handover import export
from submission_records import (begin_session_stage, begin_stage, download_stage,
                                end_stage, freeze_session_stage, freeze_stage)
from telemetry_receiver import submission_robot_rows


ROSTER = ['north', 'south', 'west', 'east']
PGM = b'P5\n3 1\n255\n\x00\xcd\xfe'


def read_csv(path):
    with path.open(encoding='utf-8', newline='') as stream:
        return list(csv.DictReader(stream))


class SubmissionRecordsTest(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.run_dir = Path(temporary.name)

    def json(self, name, data):
        (self.run_dir / name).write_text(json.dumps(data), encoding='utf-8')

    def boundaries(self, stage):
        begin = begin_stage(self.run_dir, stage, monotonic_s=100, unix_s=1000, ros_s=5)
        end = end_stage(self.run_dir, stage, 'timeout', monotonic_s=110, unix_s=1010, ros_s=15)
        self.assertEqual(begin_stage(self.run_dir, stage, monotonic_s=999), begin)
        self.assertEqual(end_stage(self.run_dir, stage, 'retry', monotonic_s=999), end)

    def freeze(self, stage, **options):
        return freeze_stage(self.run_dir, stage, roster=ROSTER, robots={}, **options)

    def map_and_targets(self):
        (self.run_dir / 'occupancy.pgm').write_bytes(PGM)
        (self.run_dir / 'cooperative-map.yaml').write_text(yaml.safe_dump(dict(
            image='occupancy.pgm', resolution=.05, origin=[1, 2, 0],
            negate=0, free_thresh=.25, occupied_thresh=.65, mode='trinary')),
            encoding='utf-8')
        self.json('targets.json', dict(frame_id='map', targets=[
            dict(id=17, type='single', x=2, y=3),
            dict(id=18, type='cooperative', x=3, y=4, yaw=None)]))
        export(self.run_dir, self.run_dir / 'cooperative-map.yaml')

    def test_stage1_map_and_no_yaw_target_and_missing_robots(self):
        self.map_and_targets()
        self.assertEqual([row['id'] for row in read_csv(self.run_dir / 'target-list.csv')], ['17', '18'])
        self.boundaries(1)
        directory = freeze_stage(self.run_dir, 1, roster=ROSTER, robots={
            'north': dict(frame_id='map', x=1, y=2, yaw=0, status='ready'),
            'west': dict(frame_id='map', x=1, y=2, yaw=0, pose_status='stale'),
            'east': dict(frame_id='odom', x=1, y=2, yaw=0)},
            target_mapping={17: dict(target_id='S1', robots_required=1)})
        self.assertEqual((directory / 'map.pgm').read_bytes(), PGM)
        self.assertEqual(yaml.safe_load((directory / 'map.yaml').read_text())['image'], 'map.pgm')
        targets = read_csv(directory / 'targets.csv')
        self.assertEqual([row['marker_id'] for row in targets], ['17', '18'])
        self.assertEqual([row['target_id'] for row in targets], ['S1', ''])
        self.assertEqual([row['robots_required'] for row in targets], ['1', ''])
        robots = read_csv(directory / 'robots.csv')
        self.assertEqual([row['robot_id'] for row in robots], ROSTER)
        self.assertEqual([row['pose_status'] for row in robots], ['available', 'missing', 'stale', 'invalid'])
        self.assertEqual([row['x'] for row in robots], ['1', '', '', ''])
        self.json('handover-targets.json', {})
        (self.run_dir / 'occupancy.pgm').write_bytes(b'changed')
        self.assertEqual(self.freeze(1), directory)
        self.assertEqual((directory / 'map.pgm').read_bytes(), PGM)

    def test_partial_stage1_and_bounded_download_integrity(self):
        self.boundaries(1)
        directory = self.freeze(1)
        manifest = json.loads((directory / 'manifest.json').read_text())
        self.assertEqual(set(manifest['missing_sources']),
                         {'map.yaml', 'map.pgm', 'target_registry', 'organizer_global_frame_transform'})
        (directory / 'unrelated.txt').write_text('private', encoding='utf-8')
        with zipfile.ZipFile(io.BytesIO(download_stage(self.run_dir, 1))) as packet:
            self.assertEqual(set(packet.namelist()), {'manifest.json', 'robots.csv', 'targets.csv'})
        from unittest.mock import patch
        with patch('submission_records.MAX_DOWNLOAD_BYTES', 1):
            with self.assertRaisesRegex(ValueError, 'download limit'):
                download_stage(self.run_dir, 1)
        (directory / 'robots.csv').write_text('modified', encoding='utf-8')
        with self.assertRaisesRegex(ValueError, 'integrity'):
            download_stage(self.run_dir, 1)
        with self.assertRaises(ValueError):
            download_stage(self.run_dir, '../2')

    def test_bad_map_does_not_publish_partial_package(self):
        self.map_and_targets()
        self.boundaries(1)
        (self.run_dir / 'occupancy.pgm').write_bytes(b'not a PGM')
        with self.assertRaisesRegex(ValueError, 'PGM'):
            self.freeze(1)
        with self.assertRaises(FileNotFoundError):
            download_stage(self.run_dir, 1)
        (self.run_dir / 'occupancy.pgm').write_bytes(PGM)
        self.assertTrue(self.freeze(1).is_dir())

    def test_stage2_assignment_and_rescue_summary_respect_cutoff(self):
        self.boundaries(2)
        self.json('single_rescue-assignment-result.json', dict(assignments=[
            dict(robot='north', kind='rescue', goal=dict(target_id=4), sent_ns=6_000_000_000),
            dict(robot='west', kind='rescue', goal=dict(target_id=5), sent_ns=16_000_000_000),
        ], completed_targets=[
            dict(success=True, target_id=4, success_evidence=dict(
                sample_time_s=8, robots=[dict(robot='north'), dict(robot='south')])),
        ]))
        directory = self.freeze(2)
        allocations = read_csv(directory / 'task_allocation.csv')
        self.assertEqual([(row['target_id'], row['elapsed_s']) for row in allocations], [('4', '1.0')])
        results = read_csv(directory / 'rescue_results.csv')
        self.assertEqual([row['elapsed_s'] for row in results], ['3'])
        self.assertEqual(json.loads(results[0]['robot_ids']), ['north', 'south'])

    def test_stage3_legacy_audit_and_explicit_events(self):
        self.boundaries(3)
        folder = self.run_dir / 'task2b-round-2'
        folder.mkdir()
        entries = [
            dict(request_id='old', timestamp_unix_s=999, content='excluded'),
            dict(request_id='current', timestamp_unix_s=1002, instruction='Original text',
                 original_instruction='  Original text\n',
                 content='actual model output', reasoning_content='internal', request={'secret': True}),
        ]
        (folder / 'inference.jsonl').write_text(
            ''.join(json.dumps(row) + '\n' for row in entries) + '{"incomplete":',
            encoding='utf-8')
        self.json('task2b-round-2/task2b-request-pending.json',
                  dict(request_id='pending', created=1009, original_instruction='Pending'))
        directory = self.freeze(3, task_updates=[
            dict(request_id='current', task_id='next', monotonic_s=104),
            dict(request_id='too-late', monotonic_s=111)],
            results=[dict(request_id='current', status='interrupted',
                          robot_ids=['north'], monotonic_s=110)])
        instructions = json.loads((directory / 'instructions.json').read_text())
        self.assertEqual([row['instruction'] for row in instructions], ['  Original text\n', 'Pending'])
        outputs = json.loads((directory / 'llm_outputs.json').read_text())
        self.assertEqual(outputs[0]['content'], 'actual model output')
        self.assertNotIn('reasoning_content', outputs[0])
        self.assertNotIn('request', outputs[0])
        updates = json.loads((directory / 'task_updates.json').read_text())
        self.assertEqual([(row['request_id'], row['elapsed_s']) for row in updates], [('current', 4)])
        self.assertEqual(read_csv(directory / 'rescue_results.csv')[0]['status'], 'interrupted')

    def test_concurrent_freeze_publishes_one_complete_package(self):
        self.boundaries(2)
        def seal(target):
            return self.freeze(2, allocations=[dict(target_id=target, monotonic_s=102)],
                               results=[dict(target_id=target, monotonic_s=103)])
        with ThreadPoolExecutor(4) as pool:
            paths = list(pool.map(seal, range(4)))
        self.assertEqual(len(set(paths)), 1)
        assigned = read_csv(paths[0] / 'task_allocation.csv')
        results = read_csv(paths[0] / 'rescue_results.csv')
        self.assertEqual(assigned[0]['target_id'], results[0]['target_id'])

    def test_operator_hooks_and_cutoff_snapshot(self):
        self.json('mission-runtime.json', dict(fleet=dict(localization_robots=ROSTER),
                  required_targets=[dict(id=17, type='single')]))
        self.json('mission-reference.json', dict(arena_in_map=[1.0, 2.0, 0.3]))
        self.json('submission-robots.json', dict(monotonic_s=time.monotonic(), ros_s=5, robots={}))
        self.assertEqual(begin_session_stage(self.run_dir, 1)['ros_s'], 5)
        self.map_and_targets()
        self.json('submission-robots.json', dict(monotonic_s=time.monotonic(), ros_s=10, robots={
            'north': dict(x=1, y=2, yaw=0, frame_id='map', status='ready'),
        }))
        directory = freeze_session_stage(self.run_dir, 1, 'operator stopped')
        manifest = json.loads((directory / 'manifest.json').read_text())
        self.assertEqual(manifest['end']['ros_s'], 10)
        self.assertEqual(manifest['global_transform']['direction'], 'map<-arena')
        self.assertEqual(read_csv(directory / 'robots.csv')[0]['status'], 'ready')
        self.assertEqual(read_csv(directory / 'targets.csv')[0]['robots_required'], '1')
        (self.run_dir / 'submission-robots.json').write_text('{')
        self.assertEqual(freeze_session_stage(self.run_dir, 1, 'retry'), directory)
        self.assertNotIn('ros_s', begin_session_stage(self.run_dir, 2))
        missing = freeze_session_stage(self.run_dir, 2, 'cutoff without telemetry')
        self.assertEqual([row['pose_status'] for row in read_csv(missing / 'robots.csv')], ['missing'] * 4)

    def test_fleet_log_and_round_results_without_summary(self):
        self.boundaries(3)
        folder = self.run_dir / 'task2b-round-2'
        folder.mkdir()
        log_entry = dict(event='FLEET_RESCUE_ASSIGNED', robot='north', goal=dict(target_id=8),
                         kind='cooperative_parking', stamp_ns=10_000_000_000)
        (self.run_dir / 'fleet-rescue.log').write_text('plain text\n' + json.dumps(log_entry) + '\n')
        self.json('task2b-round-2/cooperative-target-8.json',
                  dict(target_id=8, success=True, success_evidence=dict(
                      sample_time_s=13, robots=[dict(robot='north'), dict(robot='west')])))
        directory = self.freeze(3)
        update, = json.loads((directory / 'task_updates.json').read_text())
        self.assertEqual((update['target_id'], update['robot_ids'], update['elapsed_s']), (8, ['north'], 5.))
        result, = read_csv(directory / 'rescue_results.csv')
        self.assertEqual(json.loads(result['robot_ids']), ['north', 'west'])

    def test_receiver_snapshot_estimates_and_stale_samples(self):
        def stamp(seconds):
            return SimpleNamespace(stamp=SimpleNamespace(sec=seconds, nanosec=0))
        rotation = SimpleNamespace(x=0, y=0, z=0, w=1)
        def transform(x, y, seconds):
            return SimpleNamespace(header=stamp(seconds), transform=SimpleNamespace(
                translation=SimpleNamespace(x=x, y=y), rotation=rotation))
        samples = dict(map_odom_tf=transform(1, 2, 9), odom_base_tf=transform(3, 4, 10))
        decoded = {'north': samples, 'south': {}, 'west': dict(samples, map_odom_tf=transform(1, 2, 2))}
        data = dict(submission_robot_rows(decoded, 10))
        self.assertEqual((data['north']['x'], data['north']['y'], data['north']['yaw']), (4, 6, 0))
        self.assertEqual(data['north']['status'], 'unknown')
        self.assertEqual(data['south']['pose_status'], 'missing')
        # An unchanged map correction remains valid; odometry dates the pose.
        self.assertEqual(data['west']['pose_status'], 'available')
        self.assertEqual(data['west']['pose_stamp'], dict(sec=10, nanosec=0))


if __name__ == '__main__':
    unittest.main()
