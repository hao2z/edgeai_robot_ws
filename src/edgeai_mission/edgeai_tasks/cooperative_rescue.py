"""Cooperative rescue measurements; dispatch and recovery belong to fleet/Nav2.

Each cooperative task still checks exactly two assigned robots.
"""
import json
import math
import time

from edgeai_mapping.localization_runtime import LocalizationRuntime
from edgeai_tasks.single_rescue import live_graph_registry


class CooperativeRescue(LocalizationRuntime):
    def __init__(self,directory,config,*,node_name='cooperative_rescue'):
        super().__init__(directory,config,node_name=node_name)
        # Use the localization prepared by the mission coordinator.
        self.peer_pubs={}

    def refresh_target(self,force=False):
        """Keep the handover target unless live target updates are enabled."""
        self.target_ready=getattr(self,'target_ready',True)
        if getattr(self,'static_test',False):return False
        # Once the navigation map is frozen, AMCL errors can project a valid
        # camera detection to the wrong spot. Keep the target from that map.
        continuous = self.c.get('continuous_mapping', False)
        if self.target.get('virtual') or (not continuous and not self.c.get('update_target_during_rescue', False)):
            self.target_ready=True
            return False
        wall=time.monotonic()
        if not force and wall<getattr(self,'target_poll_after',0.):return False
        self.target_poll_after=wall+.5
        path=self.directory/'targets.json'
        if not path.exists():return False
        try:
            registry=json.loads(path.read_text())
            if registry.get('frame_id')!='map':raise ValueError('Target registry frame is not map')
            expected=getattr(self,'targets',{}).get('map_binding',{})
            if continuous:
                expected = getattr(self, 'target_graph_binding', None) or expected
                if not live_graph_registry(registry, expected):
                    raise ValueError('Target registry is outside the current live SLAM graph')
            elif expected.get('finalized'):
                binding=registry.get('map_binding',{})
                if (binding.get('epoch')!=expected.get('epoch') or binding.get('mode')!='fixed_map'
                    or not binding.get('finalized')):raise ValueError('Target registry belongs to another or unfinished map')
            target=next((t for t in registry['targets'] if t['id']==self.c['target_id']),None)
            if (target is None or not target.get('confirmed',False) or
                    any(not isinstance(target.get(k),(int,float)) or not math.isfinite(target[k])
                        for k in ('x','y','yaw'))):
                raise ValueError('Cooperative target estimate missing, unconfirmed or invalid')
        except (OSError,ValueError,KeyError,TypeError) as error:
            if self.target_ready:self.event('TARGET_UNAVAILABLE',reason=str(error))
            self.target_ready=False
            return False
        previous=self.target
        # A new registry stamp is not a new visual observation. Old odom-based
        # detections are republished through AMCL's changing map->odom transform;
        # fixed-map landmarks must not follow that localization correction.
        observed=target.get('last_observed_ns',0)
        minimum=max(previous.get('last_observed_ns',0),getattr(self,'target_observation_floor',0))
        if not continuous and observed<=minimum:
            if not getattr(self,'ignored_target_reprojection',False):
                self.event('TARGET_REPROJECTION_IGNORED',target_id=target['id'],
                           last_observed_ns=observed,minimum_observation_ns=minimum,
                           reason='No new visual observation; retain fixed-map target')
                self.ignored_target_reprojection=True
            self.target_ready=True
            return False
        self.ignored_target_reprojection=False
        shift=math.hypot(target['x']-previous['x'],target['y']-previous['y'])
        angle=abs(math.atan2(math.sin(target['yaw']-previous['yaw']),math.cos(target['yaw']-previous['yaw'])))
        changed=shift>.02 or angle>.05
        if changed or not self.target_ready:
            self.event('TARGET_UPDATED',target_id=target['id'],shift_m=shift,
                       position=[target['x'],target['y']],stamp_ns=registry.get('stamp_ns'))
        if continuous:
            self.target_graph_binding = registry['map_binding']
        self.target=target;self.target_ready=True
        return changed
