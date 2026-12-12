"""Session-owned subprocess lifecycle without task or ROS policy."""
import os
import signal
import subprocess
from pathlib import Path


class ProcessOwner:
    def __init__(self, config, config_path=None):
        self.config = config
        self.directory = Path(config["directory"])
        self.directory.mkdir(parents=True, exist_ok=True)
        self.shutdown_timeout = float(config.get("stage_management", {}).get("shutdown_timeout_s", 15.))

    def launch(self, args, filename):
        with (self.directory/filename).open('ab') as log:
            return subprocess.Popen(args, stdin=subprocess.DEVNULL, stdout=log,
                                    stderr=subprocess.STDOUT, start_new_session=True)

    def stop_process(self, process):
        if process is None:
            return
        # Signal the owner first so ROS launch can clean up its own children.
        if process.poll() is None:
            process.send_signal(signal.SIGTERM)
            try:
                process.wait(timeout=self.shutdown_timeout)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5.)
        # Non-launch preparation workers may have children in their group.
        try:
            os.killpg(process.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
