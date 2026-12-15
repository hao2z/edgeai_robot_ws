"""Both launch transports use the same authenticated supervisor contract."""
import json
from pathlib import Path
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'scripts/remote'))
from coordinator_service import Supervisor, server, extract_snapshot
from session_control import SessionControl

class ControlTests(unittest.TestCase):
    def test_active_session_rejects_another_start_or_foreign_stop(self):
        from unittest.mock import Mock
        with tempfile.TemporaryDirectory() as temp:
            supervisor=Supervisor(Path(temp)/'project',Path(temp)/'build',Path(temp)/'runs')
            supervisor.process=Mock(pid=1)
            supervisor.process.poll.return_value=None
            supervisor.session='user-running'
            with patch.object(supervisor,'stop') as stop:
                for operation in ('start','stage','stop'):
                    with self.assertRaises(ValueError):
                        supervisor.dispatch(dict(operation=operation,session='another-test',domain=196))
                stop.assert_not_called()

    def test_ssh_stages_only_the_same_prepared_bootstrap(self):
        from types import SimpleNamespace
        with tempfile.TemporaryDirectory() as temp:
            bootstrap=Path(temp)/'session-bootstrap.json'
            bootstrap.write_text('{"session_id":"physical-test","resources":{}}')
            with patch.dict('os.environ',{},clear=True),patch('session_control.resolve_ssh',return_value='ssh'),patch(
                    'session_control.subprocess.run',return_value=SimpleNamespace(returncode=0,stdout='{"staged":true}',stderr='')) as run:
                self.assertTrue(SessionControl().stage('physical-test',196,bootstrap)['staged'])
            self.assertEqual(run.call_args.kwargs['input'],bootstrap.read_text())
            self.assertIn('stage --session physical-test --domain 196 --bootstrap-stdin',run.call_args.args[0][-1])

    def test_internal_client_stages_same_bootstrap_and_starts_same_supervisor(self):
        with tempfile.TemporaryDirectory() as temp:
            directory=Path(temp)
            bootstrap=directory/'bootstrap.json';bootstrap.write_text('{"resources":{}}')
            key=directory/'key';key.write_text('isolated-test-token')
            operations=[]
            class Supervisor:
                def ensure_logs(self,domain):pass
                def service_domain(self):return 196
                def dispatch(self,request):
                    operations.append(request['operation'])
                    if request['operation']=='stage':
                        import base64
                        dest=directory/'received';dest.mkdir()
                        extract_snapshot(base64.b64decode(request['archive']),dest)
                    return dict(running=request['operation']=='start')
            service=server('isolated-test-token',Supervisor(),port=0)
            worker=threading.Thread(target=service.serve_forever);worker.start()
            try:
                with patch.dict('os.environ',EDGEAI_R1_CONTROL_URL=f'http://127.0.0.1:{service.server_port}/control',EDGEAI_R1_CONTROL_KEY=str(key)):
                    client=SessionControl()
                    client.stage('remote-test',196,bootstrap)
                    self.assertTrue(client.call('start','remote-test',196)['running'])
                self.assertEqual(operations,['stage','start'])
                self.assertEqual((directory/'received/session-bootstrap.json').read_bytes(),bootstrap.read_bytes())
            finally:service.shutdown();worker.join();service.server_close()

    def test_invalid_identity_is_rejected_before_ssh_or_http(self):
        with patch('session_control.subprocess.run') as run:
            with self.assertRaises(ValueError):SessionControl().call('start','invalid;id',196)
            run.assert_not_called()
