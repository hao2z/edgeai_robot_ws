"""Build-free deployments: robots and R1 keep their build when only configs/Python change."""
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

from source_sync import requires_build, sync_archive  # noqa: E402
import r1_sync  # noqa: E402


def write_archive(path, files):
    with tarfile.open(path, 'w:gz') as archive:
        for name, text in files.items():
            data = text.encode()
            info = tarfile.TarInfo(name)
            info.size = len(data)
            archive.addfile(info, io.BytesIO(data))


def changes(changed=(), added=(), removed=()):
    return dict(changed=list(changed), added=list(added), removed=list(removed))


class RequiresBuild(unittest.TestCase):
    def test_edited_configs_python_and_trees_are_build_free(self):
        self.assertFalse(requires_build(changes(changed=[
            'src/edgeai_navigation/config/rotation_shim.yaml',
            'src/edgeai_mission/edgeai_tasks/mixed_rescue.py',
            'src/edgeai_navigation/config/behavior_trees/navigate_with_recovery.xml',
            'src/edgeai_mission/launch/mapping_runtime.launch.py'])))
        self.assertFalse(requires_build(changes()))

    def test_compiled_sources_build_metadata_and_file_sets_require_build(self):
        for name in ('src/edgeai_mission/src/mission_coordinator.cpp', 'src/edgeai_mission/CMakeLists.txt',
                     'src/edgeai_mission/package.xml', 'src/edgeai_runtime/setup.py',
                     'src/edgeai_interfaces/action/ManageStage.action', 'src/edgeai_interfaces/msg/Note.yaml',
                     'pixi.toml', 'src/edgeai_exploration/tools/frontier.py', 'scripts/setup/build-workspace.sh'):
            self.assertTrue(requires_build(changes(changed=[name])), name)
        self.assertTrue(requires_build(changes(added=['src/edgeai_mission/edgeai_tasks/new.py'])))
        self.assertTrue(requires_build(changes(removed=['src/edgeai_mission/edgeai_tasks/old.py'])))


class SyncReport(unittest.TestCase):
    def test_sync_reports_added_changed_and_removed_files(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            project = root/'project'
            write_archive(root/'a.tar.gz', {'src/a.py': '1', 'src/b.yaml': '1'})
            first = sync_archive(root/'a.tar.gz', project)
            self.assertEqual(sorted(first['added']), ['src/a.py', 'src/b.yaml'])
            write_archive(root/'b.tar.gz', {'src/a.py': '2', 'src/b.yaml': '1'})
            self.assertEqual(sync_archive(root/'b.tar.gz', project), changes(changed=['src/a.py']))
            write_archive(root/'c.tar.gz', {'src/a.py': '2', 'src/c.py': '1'})
            third = sync_archive(root/'c.tar.gz', project)
            self.assertEqual((third['added'], third['removed'], third['changed']), (['src/c.py'], ['src/b.yaml'], []))
            self.assertTrue(requires_build(third))


class R1Plan(unittest.TestCase):
    def plan(self, remote_files, local_files, hot=False):
        with tempfile.TemporaryDirectory() as directory:
            archive = Path(directory)/'source.tar.gz'
            write_archive(archive, remote_files)
            remote = r1_sync.manifest(archive)
            write_archive(archive, local_files)
            return r1_sync.plan(archive, remote, hot)

    def test_hot_plan_accepts_task_python_only(self):
        task = 'src/edgeai_mission/edgeai_tasks/cooperative_policy.py'
        self.assertTrue(self.plan({task: 'a'}, {task: 'b'}, hot=True)['fast'])
        for frozen in ('src/edgeai_mission/config/cooperative_rescue.yaml',
                       'src/edgeai_mission/launch/mapping_runtime.launch.py'):
            decision = self.plan({task: 'a', frozen: 'a'}, {task: 'b', frozen: 'b'}, hot=True)
            self.assertFalse(decision['fast'])
            self.assertIn(frozen, decision['reason'])

    def test_build_free_edit_is_fast(self):
        decision = self.plan({'src/edgeai_mission/config/rescue_dispatch.yaml': 'a', 'src/x.cpp': 'c'},
                             {'src/edgeai_mission/config/rescue_dispatch.yaml': 'b', 'src/x.cpp': 'c'})
        self.assertTrue(decision['fast'])
        self.assertEqual(decision['changes']['changed'], ['src/edgeai_mission/config/rescue_dispatch.yaml'])

    def test_cpp_edit_and_host_scripts_need_full_deploy(self):
        self.assertFalse(self.plan({'src/x.cpp': 'a'}, {'src/x.cpp': 'b'})['fast'])
        decision = self.plan({'scripts/remote/coordinator_service.py': 'a'}, {'scripts/remote/coordinator_service.py': 'b'})
        self.assertFalse(decision['fast'])
        self.assertIn('host script', decision['reason'])


class SupervisorSync(unittest.TestCase):
    def setUp(self):
        from coordinator_service import Supervisor
        self.temporary = tempfile.TemporaryDirectory()
        root = Path(self.temporary.name)
        self.project, self.build = root/'project', root/'build'
        (self.project/'src/edgeai_mission/edgeai_tasks').mkdir(parents=True)
        (self.project/'src/edgeai_mission/edgeai_tasks/mixed_rescue.py').write_text('old')
        staged = self.build/'coordinator-source/edgeai_mission/edgeai_tasks'
        staged.mkdir(parents=True)
        (staged/'mixed_rescue.py').write_text('old')
        self.supervisor = Supervisor(project=self.project, build=self.build, runs=root/'runs')
        self.supervisor.ensure_logs = lambda *_: None

    def tearDown(self):
        self.temporary.cleanup()

    def archive(self, files):
        output = io.BytesIO()
        with tarfile.open(fileobj=output, mode='w:gz') as archive:
            for name, text in files.items():
                info = tarfile.TarInfo(name)
                info.size = len(text)
                archive.addfile(info, io.BytesIO(text.encode()))
        return output.getvalue()

    def test_replaces_existing_project_and_staged_files(self):
        (self.build/'coordinator-build.ok').touch()
        result = self.supervisor.sync(self.archive({'src/edgeai_mission/edgeai_tasks/mixed_rescue.py': 'new'}))
        self.assertEqual(result['files'], 2)
        self.assertEqual((self.project/'src/edgeai_mission/edgeai_tasks/mixed_rescue.py').read_text(), 'new')
        self.assertEqual((self.build/'coordinator-source/edgeai_mission/edgeai_tasks/mixed_rescue.py').read_text(), 'new')

    def test_rejects_new_files_unsafe_paths_and_missing_build(self):
        with self.assertRaisesRegex(ValueError, 'completed build'):
            self.supervisor.sync(self.archive({'src/edgeai_mission/edgeai_tasks/mixed_rescue.py': 'new'}))
        (self.build/'coordinator-build.ok').touch()
        with self.assertRaisesRegex(ValueError, 'existing files'):
            self.supervisor.sync(self.archive({'src/edgeai_mission/edgeai_tasks/added.py': 'x'}))
        with self.assertRaisesRegex(ValueError, 'Unsafe'):
            self.supervisor.sync(self.archive({'../escape.py': 'x'}))
        self.assertEqual((self.project/'src/edgeai_mission/edgeai_tasks/mixed_rescue.py').read_text(), 'old')

    def test_dispatch_refuses_sync_while_a_session_runs(self):
        class Running:
            pid = 1
            def poll(self):
                return None
        (self.build/'coordinator-build.ok').touch()
        self.supervisor.process = Running()
        request = dict(operation='sync', archive=base64.b64encode(
            self.archive({'src/edgeai_mission/edgeai_tasks/mixed_rescue.py': 'new'})).decode())
        with self.assertRaisesRegex(ValueError, 'already running'):
            self.supervisor.dispatch(request)

    class Running:
        pid = 1
        def poll(self):
            return None

    def hot_request(self, session, files):
        return dict(operation='hot_sync', session=session,
                    archive=base64.b64encode(self.archive(files)).decode())

    def test_hot_sync_updates_only_the_running_session_without_log_restart(self):
        (self.build/'coordinator-build.ok').touch()
        task = 'src/edgeai_mission/edgeai_tasks/mixed_rescue.py'
        with self.assertRaisesRegex(ValueError, 'running'):
            self.supervisor.dispatch(self.hot_request('s1', {task: 'new'}))
        self.supervisor.process, self.supervisor.session, self.supervisor.kind = self.Running(), 's1', 'start'
        self.supervisor.status = lambda: dict(running=True, session='s1', kind='start')
        with self.assertRaisesRegex(ValueError, 'running'):
            self.supervisor.dispatch(self.hot_request('other', {task: 'new'}))
        restarted = []
        self.supervisor.ensure_logs = lambda *_: restarted.append(True)
        result = self.supervisor.dispatch(self.hot_request('s1', {task: 'new'}))
        self.assertTrue(result['hot'])
        self.assertEqual((self.project/task).read_text(), 'new')
        self.assertEqual(restarted, [])

    def test_hot_sync_rejects_session_snapshot_configs(self):
        (self.build/'coordinator-build.ok').touch()
        (self.project/'src/edgeai_mission/config').mkdir(parents=True)
        (self.project/'src/edgeai_mission/config/cooperative_rescue.yaml').write_text('old')
        self.supervisor.status = lambda: dict(running=True, session='s1', kind='start')
        with self.assertRaisesRegex(ValueError, 'task Python only'):
            self.supervisor.dispatch(self.hot_request('s1', {'src/edgeai_mission/config/cooperative_rescue.yaml': 'new'}))
        self.assertEqual((self.project/'src/edgeai_mission/config/cooperative_rescue.yaml').read_text(), 'old')


if __name__ == '__main__':
    unittest.main()
