"""Local process ownership for stage operations; independent of ROS transport."""
import json
from edgeai_runtime.clock_config import ros_time_argument
import math
import os
from pathlib import Path
import signal
import subprocess
import threading
import time


PREPARATION = ('export_targets', 'quiesce', 'save_map', 'supplement_mapping', 'resume_exploration')
OPERATIONS = PREPARATION + ('start_mapping', 'stop_mapping', 'start_localization', 'stop_localization',
                            'activate_search', 'activate_rescue')


def identity(pid):
    try:
        fields = Path(f'/proc/{pid}/stat').read_text().rsplit(') ', 1)[1].split()
        return fields[19] if fields[0] != 'Z' else None
    except (OSError, IndexError):
        return None


def stop_record(path, timeout):
    """Only signal a session-owned process group with an unchanged identity."""
    if not path.exists():
        return
    record = json.loads(path.read_text())
    pid = record['pid']
    if identity(pid) != record['start_ticks']:
        return
    if os.getpgid(pid) != pid:
        raise RuntimeError('Owned process is not its group leader')
    os.kill(pid, signal.SIGINT)
    deadline = time.monotonic() + timeout
    while identity(pid) == record['start_ticks'] and time.monotonic() < deadline:
        time.sleep(.05)
    if identity(pid) == record['start_ticks']:
        os.killpg(pid, signal.SIGKILL)


from edgeai_runtime.process_owner import ProcessOwner


class StageRuntime(ProcessOwner):
    def __init__(self, config, config_path):
        self.config = config
        self.config_path = str(config_path)
        self.directory = Path(config['directory'])
        self.directory.mkdir(parents=True, exist_ok=True)
        self.settings = config.get('stage_management', {})
        self.shutdown_timeout = float(self.settings.get('shutdown_timeout_s', 15.))
        self.ros_now = time.monotonic  # Replaced by the owning ROS node before requests.
        self.localizer = None
        self.mapping = None
        self.perception = None
        self.detectors = []
        self.worker = None
        self.operation = ''
        self.state = 'IDLE'
        self.reason = ''
        self.details = {}
        self.lock = threading.RLock()

    def operation_clock(self, operation):
        return self.ros_now if operation in ('supplement_mapping', 'start_localization') else time.monotonic

    def timeout(self, operation, requested=0.):
        default = self.config.get('localization', {}).get('startup_timeout_s', 600.)
        limits = dict(activate_search=420., activate_rescue=420., export_targets=30., quiesce=30., save_map=90., supplement_mapping=180.,
                      start_mapping=90., stop_mapping=45.,
                      resume_exploration=30., start_localization=default,
                      stop_localization=self.shutdown_timeout*2+5.)
        value = requested or self.settings.get('operation_timeout_s', {}).get(operation, limits[operation])
        if not math.isfinite(value) or value <= 0:
            raise ValueError('Stage timeout must be positive and finite')
        return value

    def snapshot(self):
        with self.lock:
            status = dict(state=self.state, operation=self.operation, reason=self.reason,
                          details=self.details, localization=self.localization_state(),
                          mapping=dict(running=self.mapping is not None and self.mapping.poll() is None))
        return status

    def localization_state(self):
        if self.config.get('mapping',{}).get('continuous',False):
            ready=self.mapping is not None and self.mapping.poll() is None and (self.directory/'ready').exists()
            return dict(phase='READY' if ready else 'STARTING',ready=ready,backend='continuous_slam',
                        robots=self.config['fleet']['localization_robots'],
                        active_robots=self.config['fleet']['mapping_robots'])
        process = self.localizer
        if process is None:
            return dict(phase='STOPPED', ready=False)
        path = self.directory/'localization-state.json'
        try:
            data = json.loads(path.read_text())
            if not isinstance(data, dict):
                raise ValueError('Localization state is not an object')
            if process.poll() is not None:
                return dict(data, phase='FAILED', ready=False,
                            reason=data.get('reason') or 'Localization runtime exited',
                            exit_code=process.returncode)
            return data
        except (OSError, ValueError) as error:
            if process.poll() is not None:
                return dict(phase='FAILED', ready=False, reason='Localization runtime exited',
                            exit_code=process.returncode)
            return dict(phase='STARTING', ready=False, reason=str(error), transient_read_error=True)

    def stop_localization(self):
        self.stop_process(self.localizer)
        self.localizer = None
        stop_record(self.directory/'mission-owned-navigation.json', self.shutdown_timeout)

    def execute(self, operation, canceled, feedback=lambda *_: None, timeout=0.):
        if operation not in OPERATIONS:
            raise ValueError('Unknown stage operation: '+operation)
        budget = self.timeout(operation, timeout)
        with self.lock:
            if self.state == 'RUNNING':
                raise RuntimeError('Another stage operation is running')
            self.operation, self.state, self.reason = operation, 'RUNNING', ''
            self.details = {}
        clock = self.operation_clock(operation)
        deadline = clock() + budget
        result = {}
        try:
            if operation == 'start_mapping':
                if self.localizer is not None:
                    raise RuntimeError('Stop localization before restarting mapping')
                if self.mapping is None or self.mapping.poll() is not None:
                    (self.directory/'ready').unlink(missing_ok=True)
                    self.mapping=self.launch(['ros2','launch','edgeai_mission','mapping_runtime.launch.py',
                        'directory:='+str(self.directory)],'joint-mapping.log')
                self.start_perception()
                if not (self.directory/'ready').exists():
                    self.worker=self.launch(['python3','-u',str(Path(self.config['project_root'])/'scripts/ros/wait_mapping_runtime.py'),
                        str(self.directory)],'mapping-startup.log')
                    while self.worker.poll() is None:
                        self.check(canceled,deadline,clock)
                        if self.mapping.poll() is not None or self.perception.poll() is not None or any(p.poll() is not None for p in self.detectors):
                            raise RuntimeError('Mapping profile process exited during startup')
                        time.sleep(.05)
                    if self.worker.returncode:raise RuntimeError('Mapping readiness failed; see mapping-startup.log')
                result=dict(phase='READY',robots=self.config['fleet']['mapping_robots'])
            elif operation == 'stop_mapping':
                if self.localizer is not None:
                    raise RuntimeError('Stop localization before unloading the reused mapping/navigation runtime')
                self.stop_process(self.mapping);self.mapping=None
                self.stop_process(self.perception);self.perception=None
                self.stop_detectors()
                (self.directory/'ready').unlink(missing_ok=True)
                result=dict(phase='STOPPED')
            elif operation == 'stop_localization':
                self.stop_localization()
                result = dict(ready=False, phase='STOPPED')
            elif operation == 'start_localization':
                if self.config.get('mapping',{}).get('continuous',False):
                    result=self.localization_state()
                    if not result['ready']:raise RuntimeError('Continuous SLAM runtime is not ready')
                elif not self.config.get('post_mapping_localization', False):
                    result = dict(phase='DISABLED', ready=False)
                else:
                    state = self.localization_state()
                    if self.localizer is not None and state.get('ready'):
                        result = state
                    else:
                        if self.localizer is None or self.localizer.poll() is not None or state.get('phase')=='FAILED':
                            if self.config.get('resumed_from'):
                                # Mapping (which starts perception) is skipped; robot activation
                                # still enables each detector and RViz shows the copied targets.
                                self.start_perception(frozen=True)
                            self.stop_localization()
                            (self.directory/'localization-state.json').unlink(missing_ok=True)
                            self.localizer = self.launch(['python3', '-u', self.config['localization_worker_script'],
                                '--config', self.config_path], 'localization.log')
                        # A previous caller may have exhausted its wait while the
                        # owner is still starting. Reattach instead of restarting it.
                        previous = None
                        while True:
                            self.check(canceled, deadline,clock)
                            state = self.localization_state()
                            change = (state.get('phase'), state.get('step'), state.get('reason'))
                            if change != previous:
                                feedback(state.get('phase', 'STARTING'), state)
                                previous = change
                            if state.get('phase') == 'FAILED':
                                raise RuntimeError(state.get('reason', 'Localization failed'))
                            if state.get('ready'):
                                result = state
                                break
                            time.sleep(.05)
            else:
                path = self.directory/f'stage-{operation}-result.json'
                path.unlink(missing_ok=True)
                self.worker = self.launch(['python3', '-u', self.config['worker_script'],
                    '--step', operation, '--config', self.config_path], 'mission-stage.log')
                feedback('RUNNING', dict(operation=operation))
                while self.worker.poll() is None:
                    self.check(canceled, deadline,clock)
                    time.sleep(.05)
                result = json.loads(path.read_text()) if path.exists() else dict(
                    success=False, reason='Stage exited without confirmed result')
                if self.worker.returncode != 0 or not result.get('success', False):
                    raise RuntimeError(result.get('reason', 'Worker failed'))
            self.check(canceled, deadline,clock)
            with self.lock:
                self.state, self.details = 'SUCCEEDED', result
            return result
        except BaseException as error:
            if operation == 'start_mapping':
                self.stop_process(self.mapping); self.mapping = None
                self.stop_process(self.perception); self.perception = None
                self.stop_detectors()
                (self.directory/'ready').unlink(missing_ok=True)
            if operation == 'start_localization':
                state=self.localization_state()
                if canceled() or state.get('phase') in ('FAILED','STOPPED','STOPPING'):
                    self.stop_localization()
            with self.lock:
                self.state = 'CANCELED' if canceled() else 'FAILED'
                self.reason = str(error)
            raise
        finally:
            self.stop_process(self.worker)
            self.worker = None

    def start_perception(self, frozen=False):
        """ArUco registry plus per-robot detectors (own /<robot>/perception/set_enabled)."""
        if self.perception is not None and self.perception.poll() is None:
            return
        self.stop_detectors()
        from edgeai_runtime.deployment import distributed
        root=Path(self.config['project_root'])
        parameters=root/'src/edgeai_perception/config'
        camera=self.config['perception']
        targets=','.join(str(t['id'])+':'+t['type'] for t in self.config['required_targets'])
        perception_command=['python3','-u',str(root/'src/edgeai_perception/scripts/aruco_targets.py'),
            '--suspect-config',str(parameters/'suspect_targets.yaml'),
            '--suspect-navigation-config',str(self.directory/'nav2-runtime.yaml'),
            '--suspect-panel-size',str(camera['panel_size_m']),
            '--ros-args','--params-file',str(parameters/'aruco_targets.yaml'),
            '-p',ros_time_argument(self.config),'-p','camera_robots:='+','.join(self.config['fleet']['mapping_robots']),
            '-p','dictionary:='+camera['dictionary'],'-p','marker_size_m:='+str(camera['marker_size_m']),
            '-p','target_types:='+targets,'-p','output_directory:='+str(self.directory)]
        if frozen:
            # Resumed session: serve the copied registry without rewriting targets.json.
            perception_command += ['-p','frozen_registry:='+str(self.directory/'targets.json')]
        if distributed(self.config):
            perception_command += ['-p','observation_role:=registry']
        self.perception=self.launch(perception_command,'perception.log')
        if distributed(self.config):
            for robot in self.config['fleet']['robots']:
                self.detectors.append(self.launch(['python3','-u',
                    str(root/'src/edgeai_runtime/scripts/robot_profile_client.py'),
                    '--robot',robot,'--profile','perception','--session',self.directory.name,
                    '--use-sim-time',str(self.config.get('use_sim_time',True)).lower()],
                    robot+'-detector-client.log'))

    @staticmethod
    def check(canceled, deadline, clock=time.monotonic):
        if canceled():
            raise RuntimeError('Stage canceled')
        if clock() >= deadline:
            raise TimeoutError('Stage operation timed out')

    def close(self):
        self.stop_process(self.worker)
        self.worker = None
        self.stop_localization()
        self.stop_process(self.mapping);self.mapping=None
        self.stop_process(self.perception);self.perception=None
        self.stop_detectors()

    def stop_detectors(self):
        for process in self.detectors:self.stop_process(process)
        self.detectors.clear()
