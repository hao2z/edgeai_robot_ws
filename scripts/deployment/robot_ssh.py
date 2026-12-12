"""Pinned-host SSH sessions, shared by local robot deployment tools."""
from pathlib import Path
import time


def connect(profile, password):
    import paramiko
    known = Path(__file__).resolve().parents[2] / 'runtime/robot-tools/known_hosts'
    for attempt in range(3):
        client = paramiko.SSHClient()
        client.load_system_host_keys()
        if known.exists():
            client.load_host_keys(str(known))
        client.set_missing_host_key_policy(paramiko.RejectPolicy())
        try:
            client.connect(profile['host'], username=profile['username'], password=password,
                           timeout=12, banner_timeout=15, auth_timeout=15,
                           look_for_keys=False, allow_agent=False)
            client.get_transport().set_keepalive(10)
            return client
        except (paramiko.AuthenticationException, paramiko.BadHostKeyException):
            client.close()
            raise
        except (OSError, paramiko.SSHException):
            client.close()
            if attempt == 2:
                raise
            time.sleep(1)
