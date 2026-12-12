"""Generate directional ROS bridge routes for one configured fleet."""
import argparse
import json
from pathlib import Path
import re


SCAN_UPLINK = 'slam/outgoing_scan'
SCAN_DOWNLINK = 'slam/incoming_scan'
HUB_TOPICS = ('/map', '/slam_toolbox/anchor_graph', '/joint_mapping/status')
ROBOT_SNAPSHOT = '/mapping/runtime/robot_snapshot'


def fleet_names(config):
    robots = config['fleet']['localization_robots']
    if (not isinstance(robots, (list, tuple)) or not robots or
            any(not isinstance(r, str) or not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*', r)
                for r in robots) or len(set(robots)) != len(robots)):
        raise ValueError('Invalid fleet namespaces')
    return tuple(robots)


def routes(config, role, robot=None, shared=False):
    robots = fleet_names(config)
    fleet = '(?:'+'|'.join(re.escape(r) for r in robots)+')'
    upstream = ['/clock', '/map', '/fleet/telemetry', '/targets/estimates',
                '/joint_mapping/status', '/mapping/runtime/state', '/explore/available_frontiers',
                '/'+fleet+'/navigation_authority/state',
                '/'+fleet+'/targets/suspected', '/'+fleet+'/explore/(?:candidates|available_frontiers)',
                '/'+fleet+'/exploration_complete']
    distributed = config.get('deployment', {}).get('mode') == 'distributed'
    hub_topics = (*HUB_TOPICS, f'/cooperative_rescue/peer_pose/{fleet}')
    if distributed:
        upstream.remove('/fleet/telemetry')
        upstream = [topic for topic in upstream if topic not in HUB_TOPICS]
        upstream += ['/'+fleet+'/telemetry', '/'+fleet+'/runtime/state']
    downstream = ['/mission/state', '/mission/stages/state',
                  '/(?:exploration|target_search|single_rescue|cooperative_rescue)/(?:task_state|fleet_status|state)']
    if distributed:
        upstream += [f'/{fleet}/{SCAN_UPLINK}', f'/{fleet}/slam_toolbox/anchor_graph',
                     f'/{fleet}/slam/(?:map|pose)']
        downstream += [f'/{fleet}/{SCAN_DOWNLINK}', f'/{fleet}/slam/map_alignment', *hub_topics]
    services = ['/mapping/runtime/(?:snapshot|status)',
                '/'+fleet+'/runtime/(?:set_enabled|restart_navigation)',
                '/'+fleet+'/navigation_authority/(?:stop|set_manual)',
                '/'+fleet+'/(?:local_costmap|global_costmap)/get_costmap',
                '/'+fleet+'/escape_occupied/start_occupancy']
    actions = ['/mapping/runtime/manage', '/'+fleet+'/runtime/run_profile', '/'+fleet+'/navigate_to_pose',
               '/'+fleet+'/navigation/(?:assigned_frontier_to_pose|heading_to_pose|rescue_to_pose|cooperative_to_pose)',
               '/'+fleet+'/navigation_backend/(?:spin|drive_on_heading|backup|escape_occupied|escape_occupied_unchecked)']
    control_services = ['/mission/stages/status', '/mission/stop', '/mission/control/(?:status|runtime_status|restart)',
                        '/mission/start_stage/(?:mapping|target_search|rescue|task2b)']
    if distributed:
        services += [f'/{fleet}/slam_toolbox/(?:finalize_anchors|export_graph)']
        control_services.append('/slam_toolbox/(?:finalize_anchors|export_graph)')
    local = dict(publishers=upstream, subscribers=downstream,
                 service_servers=services, service_clients=control_services,
                 action_servers=actions, action_clients=['/mission/stages/manage'])
    if robot is not None:
        if role != 'local' or robot not in robots:
            raise ValueError('A robot route owner must be a registered local robot')
        # Exact, disjoint ownership: shared DDS discovery must not turn each
        # robot bridge into a relay for every other bridge's imported traffic.
        robot_prefix = '/'+robot+'/'
        for key in local:
            selected = []
            for pattern in local[key]:
                if distributed and key == 'subscribers' and pattern in hub_topics:
                    selected.append(pattern)
                elif '/'+fleet+'/' in pattern:
                    selected.append(pattern.replace('/'+fleet+'/', robot_prefix))
                elif shared:
                    selected.append(pattern)
            local[key] = selected
    if role == 'local':
        # Zenoh routes these queries between robot bridges without R1 DDS proxies.
        if distributed:
            if shared or robot is None:
                local['service_servers'] = [*local['service_servers'], ROBOT_SNAPSHOT]
            if not shared or robot is None:
                local['service_clients'] = [*local['service_clients'], ROBOT_SNAPSHOT]
            if robot is not None:
                local['publishers'].append(f'/{robot}/targets/observations')
                if shared:
                    local['subscribers'] += [f'/{peer}/targets/observations' for peer in robots if peer != robot]
                else:
                    local['subscribers'] += ['/targets/estimates', '/mapping/runtime/state']
                lifecycle = 'slam_toolbox/(?:get_state|change_state)'
                local['service_servers'].append(f'/{robot}/{lifecycle}')
                if shared:
                    local['service_clients'] += [f'/{peer}/{lifecycle}' for peer in robots if peer != robot]
        return local
    return dict(publishers=downstream, subscribers=upstream,
                service_servers=control_services, service_clients=services,
                action_servers=['/mission/stages/manage'], action_clients=actions)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config', type=Path, required=True)
    p.add_argument('--role', choices=('local', 'remote'), required=True)
    p.add_argument('--robot', help='Own only this robot namespace')
    p.add_argument('--shared', action='store_true', help='Also own shared mapping/operator routes')
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    a.output.write_text(json.dumps(routes(json.loads(a.config.read_text()), a.role, a.robot, a.shared), indent=2)+'\n')
