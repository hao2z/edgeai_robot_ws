"""Bidirectional ROS graph for the authenticated isolated simulation domains."""
import re

from mission_routes import SCAN_DOWNLINK, SCAN_UPLINK


def monitor_topics():
    # Rust regex (used by the bridge) has no negative lookahead. Accept
    # suffixes that end early, differ at one character, or extend a scan name.
    scan_topics = (SCAN_UPLINK, SCAN_DOWNLINK)
    next_chars = {}
    for topic in scan_topics:
        for i, char in enumerate(topic):
            next_chars.setdefault(topic[:i], set()).add(char)
    allowed = [
        f'{prefix}(?:[^{re.escape("".join(sorted(chars)))}].*)?'
        for prefix, chars in next_chars.items()
    ]
    allowed.extend(f'{topic}.+' for topic in scan_topics)
    return r'/[^/]+(?:/(?:' + '|'.join(allowed) + '))?'


def routes(robots, role, *, images=False, costmaps=False):
    if role not in ('local', 'remote'):
        raise ValueError('Invalid bridge role')
    if not robots or any(not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*', r) for r in robots):
        raise ValueError('Invalid robot namespaces')
    # One-way data export avoids a second writer for local telemetry/authority
    # topics when this monitor router shares DDS with the robot bridges.
    # Operator requests travel in the opposite direction only.
    fleet='(?:'+'|'.join(re.escape(r) for r in robots)+')'
    remote=dict(publishers=[monitor_topics()], subscribers=[f'/{fleet}/(?:goal_pose|initialpose|cmd_vel)'],
                service_servers=[f'/{fleet}/navigation_authority/(?:stop|set_manual|set_goal_heading)',
                                 f'/{fleet}/runtime/(?:set_enabled|restart_navigation)',
                                 '/mission/(?:stop|control/(?:status|runtime_status|restart)|stages/status)',
                                 '/mission/start_stage/(?:mapping|target_search|rescue|task2b)'],
                service_clients=[],action_servers=['/mission/stages/manage'],action_clients=[])
    if role=='remote':return remote
    return dict(publishers=remote['subscribers'],subscribers=remote['publishers'],
                service_servers=[],service_clients=remote['service_servers'],
                action_servers=[],action_clients=remote['action_servers'])
