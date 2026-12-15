"""A new session resumes from an earlier R1 session's map/targets at the rescue stage."""
import base64
import io
import json
from pathlib import Path
import sys
import tarfile
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/'scripts/deployment'), str(ROOT/'scripts/remote')]

from coordinator_service import Supervisor, validate  # noqa: E402

PREVIOUS = {
    'cooperative-map.yaml': 'image: cooperative-map.pgm\n',
    'cooperative-map.pgm': 'P5',
    'localization-handover.json': '{"namespaces": ["robot3"], "poses": [[0, 0, 0]], "odom": {}}',
    'targets.json': '{"map_binding": {"finalized": true}, "targets": []}',
    'localization-graph.posegraph': 'g',
    'localization-graph.data': 'd',
    'localization-graph.ready': '',
    'mission-reference.json': '{}',
    'events.jsonl': 'not copied',
}


def bootstrap(session, resumed_from=None, backend='slam', resume=None):
    runtime = dict(directory='/local/'+session, localization=dict(backend=backend))
    if resumed_from:
        runtime['resumed_from'] = resumed_from
    if resume is not None:
        runtime['resume'] = resume
    resources = {'mission-runtime.json': runtime, 'cooperative-map.yaml': 'image: placeholder.pgm\n'}
    encoded = {name: base64.b64encode((value if isinstance(value, str) else json.dumps(value)).encode()).decode()
               for name, value in resources.items()}
    data = json.dumps(dict(session_id=session, source_directory='/local/'+session,
                           source_root='/local', resources=encoded)).encode()
    output = io.BytesIO()
    with tarfile.open(fileobj=output, mode='w:gz') as archive:
        info = tarfile.TarInfo('session-bootstrap.json')
        info.size = len(data)
        archive.addfile(info, io.BytesIO(data))
    return base64.b64encode(output.getvalue()).decode()


class SupervisorResume(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        root = Path(self.temporary.name)
        self.runs = root/'runs'
        self.supervisor = Supervisor(project=root/'project', build=root/'build', runs=self.runs)
        self.previous = self.runs/'physical-old'
        self.previous.mkdir(parents=True)
        for name, text in PREVIOUS.items():
            (self.previous/name).write_text(text)
        (self.previous/'coordinator-checkpoint.json').write_text(json.dumps(dict(
            session='physical-old', stage='integrated', localization_ready=True,
            missing_targets=[10, 21], rescue_results=[{'target': 10}])))

    def tearDown(self):
        self.temporary.cleanup()

    def stage(self, session='physical-new', resumed_from='physical-old', **kwargs):
        request = dict(operation='stage', session=session, domain=199,
                       archive=bootstrap(session, resumed_from, **kwargs), resume_from='physical-old')
        validate(request)
        return self.supervisor.dispatch(request)

    def test_copies_products_and_starts_at_rescue(self):
        self.stage()
        new = self.runs/'physical-new'
        for name in ('cooperative-map.yaml', 'cooperative-map.pgm', 'targets.json',
                     'localization-handover.json', 'localization-graph.posegraph', 'mission-reference.json'):
            self.assertEqual((new/name).read_text(), PREVIOUS[name])
        self.assertFalse((new/'events.jsonl').exists())
        checkpoint = json.loads((new/'coordinator-checkpoint.json').read_text())
        self.assertEqual(checkpoint, dict(session='physical-new', stage='rescue', localization_ready=False,
                                          missing_targets=[10, 21], rescue_results=[], task2b_results=[]))
        # The launch-time install must not overwrite the resumed map with the local placeholder.
        resources = json.loads((new/'session-bootstrap.json').read_text())['resources']
        self.assertNotIn('cooperative-map.yaml', resources)
        self.assertIn('mission-runtime.json', resources)
        self.assertEqual(json.loads((new/'resume-source.json').read_text())['session'], 'physical-old')

    def test_task2b_with_prior_free_localization_drops_the_earlier_pose(self):
        self.stage(resume=dict(stage='task2b', fresh_localization=True))
        new = self.runs/'physical-new'
        self.assertFalse((new/'localization-handover.json').exists())
        self.assertEqual((new/'cooperative-map.pgm').read_text(), PREVIOUS['cooperative-map.pgm'])
        self.assertEqual(json.loads((new/'coordinator-checkpoint.json').read_text())['stage'], 'task2b')
        source = json.loads((new/'resume-source.json').read_text())
        self.assertEqual((source['stage'], source['fresh_localization']), ('task2b', True))

    def test_rejects_unknown_resume_stage(self):
        with self.assertRaisesRegex(ValueError, 'resume stage'):
            self.stage(resume=dict(stage='mapping'))
        self.assertFalse((self.runs/'physical-new').exists())

    def test_rejects_undeclared_or_incomplete_resume_and_cleans_up(self):
        with self.assertRaisesRegex(ValueError, 'resumed_from'):
            self.stage(resumed_from=None)
        self.assertFalse((self.runs/'physical-new').exists())
        (self.previous/'localization-graph.data').unlink()
        with self.assertRaisesRegex(ValueError, 'localization graph'):
            self.stage()
        (self.previous/'targets.json').unlink()
        with self.assertRaisesRegex(ValueError, 'targets.json'):
            self.stage()
        self.assertFalse((self.runs/'physical-new').exists())

    def test_rejects_session_without_completed_search(self):
        (self.previous/'coordinator-checkpoint.json').write_text(json.dumps(dict(session='physical-old')))
        with self.assertRaisesRegex(ValueError, 'target search'):
            self.stage()

    def test_validate_restricts_resume_field(self):
        with self.assertRaisesRegex(ValueError, 'resume_from'):
            validate(dict(operation='start', session='a', resume_from='physical-old'))
        with self.assertRaisesRegex(ValueError, 'resume_from'):
            validate(dict(operation='stage', session='a', resume_from='../etc'))


class LocalMark(unittest.TestCase):
    def test_marks_runtime_and_restages_bootstrap(self):
        from resume_session import mark
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)/'physical-new'
            directory.mkdir()
            config = dict(directory=str(directory), project_root=str(ROOT), map_basename=str(directory/'map'),
                          fleet=dict(running_navigation_robots=['robot3']))
            (directory/'mission-runtime.json').write_text(json.dumps(config))
            mark(directory, 'physical-old')
            saved = json.loads((directory/'mission-runtime.json').read_text())
            self.assertEqual(saved['resumed_from'], 'physical-old')
            self.assertEqual(saved['fleet']['running_navigation_robots'], [])
            staged = json.loads((directory/'session-bootstrap.json').read_text())
            runtime = json.loads(base64.b64decode(staged['resources']['mission-runtime.json']))
            self.assertEqual(runtime['resumed_from'], 'physical-old')
            self.assertEqual(saved['resume'], dict(stage='rescue', fresh_localization=False))
            mark(directory, 'physical-old', 'task2b', True)
            saved = json.loads((directory/'mission-runtime.json').read_text())
            self.assertEqual(saved['resume'], dict(stage='task2b', fresh_localization=True))
            with self.assertRaises(ValueError):
                mark(directory, 'physical-old', 'mapping')
            with self.assertRaises(ValueError):
                mark(directory, 'physical-new')


if __name__ == '__main__':
    unittest.main()
