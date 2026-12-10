"""Resolve the SSH executable shared by preflight and session management."""
import os
import shutil


def resolve_ssh():
    explicit = os.environ.get('EDGEAI_R1_SSH')
    if explicit:
        executable = shutil.which(explicit)
        if not executable:
            raise ValueError(f'EDGEAI_R1_SSH is not executable: {explicit}')
        return executable
    return shutil.which('ssh.exe') or shutil.which('ssh')
