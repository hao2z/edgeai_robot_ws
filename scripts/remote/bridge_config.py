"""Generate a Zenoh bridge config without changing the local ROS middleware."""
import argparse
import json
from pathlib import Path

# R1 uses several virtual NICs. LOCALHOST discovery alone can still advertise
# an automatically selected pod NIC; pin the host bridge and container ROS to
# loopback and explicit unicast peers instead. No change to local robot DDS.
REMOTE_CYCLONEDDS_URI = (
    '<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/>'
    '</Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery>'
    '<ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>200</MaxAutoParticipantIndex>'
    '<Peers><Peer Address="127.0.0.1"/></Peers></Discovery></Domain></CycloneDDS>'
)


def make_config(role, domain, endpoint, token_file, routes=None):
    token = Path(token_file).read_text().strip()
    if not token:
        raise ValueError('Empty bridge credential')
    auth = {'user': 'edgeai', 'password': token} if role == 'local' else {
        'dictionary_file': str(Path(token_file).with_suffix('.users').resolve())}
    if role == 'remote':
        users = Path(auth['dictionary_file'])
        users.write_text('edgeai:' + token + '\n')
        users.chmod(0o600)
    return {
        'mode': 'client' if role == 'local' else 'router',
        'connect': {'endpoints': [endpoint] if role == 'local' else []},
        'listen': {'endpoints': [] if role == 'local' else [endpoint]},
        'scouting': {'multicast': {'enabled': False}, 'gossip': {'enabled': False}},
        'transport': {
            'auth': {'usrpwd': auth},
            # Serialized SLAM graph replies can exceed 10 MB. Compress those
            # transfers and reserve enough batches without changing ROS QoS.
            'unicast': {'compression': {'enabled': True}},
            'link': {'tx': {'queue': {'size': {'data': 16}}}},
        },
        'plugins': {'ros2dds': {
            'domain': domain,
            # The host bridge and host-network container must use the same
            # localhost discovery mode, including its unicast peer discovery.
            **({'ros_automatic_discovery_range': 'LOCALHOST'} if role == 'remote' else {}),
            # Slow management/resource operations must not lose their reply at
            # the transport's former 15s limit while still running remotely.
            # Specific expressions precede the catch-all (Zenoh 1.10.2 syntax).
            'queries_timeout': {'default': 5.0, 'services': [
                '.*/runtime/(set_enabled|restart_navigation)=120.0',
                '/?mapping/runtime/(snapshot|robot_snapshot)=120.0',
                '.*/slam_toolbox/(export_graph|finalize_anchors)=120.0',
                '.*=15.0'],
                'actions': {'send_goal': 15.0, 'cancel_goal': 15.0, 'get_result': 86400.0}},
        }},
    }


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--role', choices=('local', 'remote'), required=True)
    p.add_argument('--domain', type=int, required=True)
    p.add_argument('--endpoint', required=True)
    p.add_argument('--token-file', type=Path, required=True)
    p.add_argument('--routes', type=Path, help='Deprecated; interfaces are unrestricted')
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    if not 0 <= a.domain <= 232:
        p.error('DDS domain must be between 0 and 232')
    c = make_config(a.role, a.domain, a.endpoint, a.token_file)
    a.output.parent.mkdir(parents=True, exist_ok=True)
    a.output.write_text(json.dumps(c, indent=2) + '\n')
    a.output.chmod(0o600)


if __name__ == '__main__':
    main()
