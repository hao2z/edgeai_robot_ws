"""Same supervisor protocol over SSH, or R1-internal authenticated HTTP."""
import base64
import io
import json
import os
from pathlib import Path
import subprocess
import tarfile
from urllib.request import Request, urlopen
from ssh_client import resolve_ssh
from coordinator_service import validate

class SessionControl:
    def call(self,operation,session='default',domain=199,**fields):
        payload=dict(operation=operation,session=session,domain=domain,**fields)
        validate(payload)
        url=os.environ.get('EDGEAI_R1_CONTROL_URL')
        if url:
            token=Path(os.environ['EDGEAI_R1_CONTROL_KEY']).read_text().strip()
            request=Request(url,json.dumps(payload).encode(),headers={
                'Authorization':'Bearer '+token,'Content-Type':'application/json'})
            with urlopen(request,timeout=110) as response:return json.load(response)
        if fields:raise ValueError('Use stage() for resource transfer')
        return self.ssh(f'{operation} --session {session} --domain {domain}')

    def ssh(self,arguments,data=None):
        ssh=resolve_ssh()
        if not ssh:raise RuntimeError('SSH client unavailable')
        result=subprocess.run([ssh,'-o','BatchMode=yes','-o','StrictHostKeyChecking=yes',
            '-o','ConnectTimeout=10','r1','python3 ~/edgeai-coordinator/scripts/coordinator_ctl.py '+arguments],
            input=data,text=True,capture_output=True,timeout=110)
        if result.returncode:raise RuntimeError('R1 SSH: '+(result.stderr or result.stdout).strip())
        return json.loads(result.stdout)

    def stage(self,session,domain,bootstrap):
        validate(dict(operation='stage',session=session,domain=domain))
        data=Path(bootstrap).read_bytes()
        if os.environ.get('EDGEAI_R1_CONTROL_URL'):
            buffer=io.BytesIO()
            with tarfile.open(fileobj=buffer,mode='w:gz') as archive:
                entry=tarfile.TarInfo('session-bootstrap.json');entry.size=len(data)
                archive.addfile(entry,io.BytesIO(data))
            return self.call('stage',session,domain,archive=base64.b64encode(buffer.getvalue()).decode())
        return self.ssh(f'stage --session {session} --domain {domain} --bootstrap-stdin',data.decode())
