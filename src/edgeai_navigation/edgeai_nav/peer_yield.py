"""Navigation-owned idle-peer yielding; grid evidence never authorizes motion."""
import math
from itertools import combinations

from nav2_msgs.action import ComputePathToPose, NavigateToPose
from tf2_ros import TransformException

from edgeai_nav.yield_routes import GridRoutes


class PeerYieldUnit:
    def __init__(self, node, pending):
        self.node, self.pending = node, pending
        self.context = None
        self.attempts = {}
        self.navigation = {}

    def pose(self, robot):
        return self.node.tf_pose((robot+'/' if robot else '')+'base_footprint')

    def idle(self, robot):
        # Task availability, not a transient odometry speed sample, permits yielding.
        return robot not in self.pending and self.node.states.get(robot, {}).get('phase') == 'IDLE'

    def nearby_peers(self, robot, start, skipped=None):
        n = self.node
        nearby = n.c['yielding'].get('yield_nearby_radius_m', math.inf)
        peers = {}
        for peer in n.robots:
            if peer == robot:
                continue
            try:
                pose = self.pose(peer)
            except (RuntimeError, TransformException) as error:
                if skipped is not None:
                    skipped[peer] = dict(reason='pose_unavailable', detail=str(error))
                continue
            distance = math.dist(start[:2], pose[:2])
            if distance <= nearby:
                peers[peer] = pose
            elif skipped is not None:
                skipped[peer] = dict(reason='outside_range', distance_m=round(distance, 3))
        return peers

    def diagnose(self, failures):
        n = self.node; n.check_owner(); self.context = None
        c = n.c.get('yielding', {})
        if not c.get('enabled', False) or n.map is None:
            raise RuntimeError('Peer yielding disabled or map unavailable')
        routes = GridRoutes(n.map, c['yield_body_radius_m'], c['yield_max_cells'],
                            allow_unknown=c.get('yield_allow_unknown', True))
        seen = set()
        for failure in failures:
            robot, goal = failure['robot'], failure['goal']
            key = (robot, tuple(goal[:2]))
            if key in seen:continue
            seen.add(key)
            start = self.pose(robot)
            skipped = {}
            peers = self.nearby_peers(robot, start, skipped)
            n.event('BLOCKAGE_PEERS', robot=robot, start=start, goal=goal,
                    range_m=c.get('yield_nearby_radius_m'), peers=list(peers), skipped=skipped)
            if not peers:
                continue
            baseline = routes.route(start, goal)
            occupied = (routes.route(start, goal, peers=tuple(peers.values()))
                        if baseline['status']=='reachable' else {'status':'not_checked'})
            blockers = []
            if occupied['status']=='unreachable':
                # Find the smallest set of vehicles whose departure opens a route.
                for count in range(1,len(peers)+1):
                    for removed in combinations(peers,count):
                        remaining = tuple(p for r,p in peers.items() if r not in removed)
                        if not remaining or routes.route(start,goal,peers=remaining)['status']=='reachable':
                            blockers.append(removed)
                    if blockers:
                        break
            classification = ('peer_blocks_static_route' if blockers else
                              'route_available' if occupied['status']=='reachable' else 'inconclusive')
            n.event('BLOCKAGE_DIAGNOSIS', robot=robot, peers=list(peers),
                    blocking_sets=blockers, classification=classification, baseline=baseline['status'],
                    with_peer=occupied['status'], evidence='static_map_body_overlay')
            if blockers:
                blockers.sort(key=lambda group: (sum(not self.idle(r) for r in group),
                              sum(math.dist(start[:2],peers[r][:2]) for r in group),group))
                candidates = tuple(dict.fromkeys(r for group in blockers for r in
                    sorted(group,key=lambda r:(not self.idle(r),math.dist(start[:2],peers[r][:2]),r))))
                peer = candidates[0]
                self.context = dict(requester=robot, peer=peer, candidates=candidates, peers=peers, goal=goal,
                                    routes=routes, path=baseline['path'], start=start, parked=peers[peer])
                return {}
        raise RuntimeError('No confirmed peer blockage')

    def continue_yield(self, previous):
        """Actual navigation still failed; retain the implicated peers, refresh poses."""
        n=self.node;n.check_owner()
        requester=previous['requester']
        start=self.pose(requester)
        peers=self.nearby_peers(requester,start)
        candidates=tuple(peer for peer in previous['candidates'] if peer in peers)
        if not candidates:raise RuntimeError('Previously blocking peers are no longer nearby')
        routes=GridRoutes(n.map,n.c['yielding']['yield_body_radius_m'],n.c['yielding']['yield_max_cells'],
                          allow_unknown=n.c['yielding'].get('yield_allow_unknown',True))
        baseline=routes.route(start,previous['goal'])
        self.context=dict(previous,start=start,peers=peers,candidates=candidates,routes=routes,
                          path=baseline['path'] if baseline['status']=='reachable' else previous['path'])
        n.event('YIELD_CONTINUED',robot=requester,peers=list(candidates),
                reason='Actual navigation failed after successful peer yield')

    def select(self):
        n = self.node; n.check_owner(); c = self.context
        if c is None:raise RuntimeError('No peer blockage selected')
        settings = n.c['yielding']
        peer = c['peer']
        if not self.idle(peer):
            raise RuntimeError('Peer yielding requires idle peer')
        if self.attempts.get(peer, 0) >= settings['yield_max_attempts']:
            raise RuntimeError('Peer yield attempt budget exhausted')
        others = tuple(pose for r,pose in c['peers'].items() if r != peer)
        candidate = c['routes'].yielding_pose(c['parked'], c['start'], c['path'], settings, other_peers=others)
        if candidate is None:raise RuntimeError('No bounded off-route yielding pose')
        goal = [candidate['x'], candidate['y'], c['parked'][2]]
        # Failed attempts are bounded even when native verification rejects the proposal.
        self.attempts[peer] = self.attempts.get(peer, 0)+1
        terminal = n.action(n.plan[peer], ComputePathToPose.Goal(
            goal=n.goal_pose(goal), planner_id='GridBased'), 15.)
        result = terminal.result
        if (terminal.status != 4 or result.error_code != 0 or not result.path.poses
                or result.path.header.frame_id != 'map'):
            raise RuntimeError('Native planner rejected yielding pose')
        # Native planning and execution retain the live peer-footprint layer.
        c['yield_goal'] = goal
        n.event('YIELD_SELECTED', robot=peer or 'robot1', requester=c['requester'] or 'robot1', goal=goal)
        return {}

    def dispatch(self):
        n = self.node; n.check_owner(); c = self.context
        if c is None or 'yield_goal' not in c:raise RuntimeError('No verified yielding goal')
        if not self.idle(c['peer']):
            raise RuntimeError('Yield dispatch requires idle peer')
        peer = c['peer']
        if peer not in self.navigation:
            from rclpy.action import ActionClient
            # Yielding is position-only navigation, not final rescue alignment.
            self.navigation[peer] = ActionClient(n, NavigateToPose,
                '/'+(peer+'/' if peer else '')+'navigation/yield_to_pose')
        client = self.navigation[peer]
        n.wait(client.server_is_ready, 10., True)
        n.begin_yield(peer)
        sent = client.send_goal_async(NavigateToPose.Goal(pose=n.goal_pose(c['yield_goal'])))
        try:n.wait(sent.done, 10., True)
        except RuntimeError as cause:
            # An acceptance timeout does not prove that the robot stayed idle.
            # Cancel a late acceptance and stop task retries until task cleanup.
            def cancel_late(future):
                handle = future.result()
                if handle.accepted:
                    n.handles.append(handle)
                    handle.cancel_goal_async()
            sent.add_done_callback(cancel_late)
            error = RuntimeError('Yield goal acceptance unknown'); error.category = 'fatal'
            raise error from cause
        handle = sent.result()
        if not handle.accepted:raise RuntimeError('Yield navigation rejected')
        self.pending[peer] = (handle, handle.get_result_async(), c['yield_goal'])
        n.handles.append(handle)
        c['deadline'] = n.now()+n.c['yielding']['yield_navigation_timeout_s']
        n.event('YIELD_STARTED', robot=peer or 'robot1', requester=c['requester'] or 'robot1', goal=c['yield_goal'])
        return dict(complete=False)

    def poll(self):
        n = self.node; n.check_owner(); c = self.context
        if c is None:raise RuntimeError('No active yielding operation')
        peer = c['peer']; handle, future, _ = self.pending[peer]
        if not future.done():
            if n.now() >= c['deadline']:
                canceled = handle.cancel_goal_async()
                try:n.wait(lambda:canceled.done() and future.done(), 8., True)
                except RuntimeError as cause:
                    error = RuntimeError('Yield cancellation terminal unknown'); error.category = 'fatal'; raise error from cause
                del self.pending[peer]
                if handle in n.handles:n.handles.remove(handle)
                self.context = None
                n.event('YIELD_RESULT', robot=peer or 'robot1', status=future.result().status,
                        success=False, reason='navigation timeout; cancellation confirmed')
                raise RuntimeError('Yield navigation timed out')
            return dict(complete=False)
        terminal = future.result()
        if terminal.status == 5:
            del self.pending[peer]
            if handle in n.handles:n.handles.remove(handle)
            error = RuntimeError('Yield navigation canceled externally'); error.category = 'fatal'; raise error
        del self.pending[peer]
        if handle in n.handles:n.handles.remove(handle)
        okay = terminal.status == 4 and terminal.result.error_code == 0
        # Navigation is authoritative. TF and the approximate route model are
        # diagnostic only; neither may overturn an already successful action.
        progress=released=None
        diagnostic_reason=''
        if okay:
            try:
                after=self.pose(peer)
                progress=math.dist(after[:2],c['parked'][:2])
                start=self.pose(c['requester'])
                peers=dict(c['peers'],**self.nearby_peers(c['requester'],start))
                peers[peer]=after
                released=c['routes'].route(start,c['goal'],peers=tuple(peers.values()))['status']=='reachable'
            except (RuntimeError,TransformException) as error:
                diagnostic_reason=str(error)
        n.event('YIELD_RESULT', robot=peer or 'robot1', status=terminal.status,
                error=terminal.result.error_code, distance_m=progress, route_released=released,
                success=okay, diagnostic_reason=diagnostic_reason)
        self.context = None
        if not okay:
            raise RuntimeError(f'Yield navigation failed: status={terminal.status}, error={terminal.result.error_code}')
        return dict(complete=True, route_released=released)
