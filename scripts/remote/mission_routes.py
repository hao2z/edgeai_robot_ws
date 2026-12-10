"""Generate directional ROS bridge routes for one configured fleet."""
import argparse
import json
from pathlib import Path
import re


def routes(config, role):
    robots = config['fleet']['localization_robots']
    if not robots or any(not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*', r) for r in robots):
        raise ValueError('Invalid fleet namespaces')
    fleet = '(?:'+'|'.join(re.escape(r) for r in robots)+')'
    upstream = ['/clock', '/map', '/fleet/telemetry', '/targets/estimates',
                '/joint_mapping/status', '/mapping/runtime/state', '/explore/available_frontiers',
                '/'+fleet+'/navigation_authority/state',
                '/'+fleet+'/targets/suspected', '/'+fleet+'/explore/(?:candidates|available_frontiers)',
                '/'+fleet+'/exploration_complete']
    downstream = ['/mission/state', '/mission/stages/state',
                  '/(?:exploration|target_search|single_rescue|cooperative_rescue)/(?:task_state|fleet_status|state)']
    services = ['/mapping/runtime/(?:snapshot|status)',
                '/'+fleet+'/runtime/(?:set_enabled|restart_navigation)',
                '/'+fleet+'/navigation_authority/(?:stop|set_manual)',
                '/'+fleet+'/(?:local_costmap|global_costmap)/get_costmap',
                '/'+fleet+'/escape_occupied/start_occupancy']
    actions = ['/mapping/runtime/manage', '/'+fleet+'/navigate_to_pose',
               '/'+fleet+'/navigation/(?:assigned_frontier_to_pose|heading_to_pose|rescue_to_pose|cooperative_to_pose)',
               '/'+fleet+'/navigation_backend/(?:spin|drive_on_heading|backup|escape_occupied|escape_occupied_unchecked)']
    control_services = ['/mission/stages/status', '/mission/stop', '/mission/control/status',
                        '/mission/start_stage/(?:mapping|target_search|rescue|task2b)']
    local = dict(publishers=upstream, subscribers=downstream,
                 service_servers=services, service_clients=control_services,
                 action_servers=actions, action_clients=['/mission/stages/manage'])
    if role == 'local':
        return local
    return dict(publishers=downstream, subscribers=upstream,
                service_servers=control_services, service_clients=services,
                action_servers=['/mission/stages/manage'], action_clients=actions)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config', type=Path, required=True)
    p.add_argument('--role', choices=('local', 'remote'), required=True)
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    a.output.write_text(json.dumps(routes(json.loads(a.config.read_text()), a.role), indent=2)+'\n')
