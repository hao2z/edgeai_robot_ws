"""Derive a robot's runtime config without duplicating controller tuning."""
from copy import deepcopy
import json
import math
from pathlib import Path


def frontier_endpoint_geometry(config):
    """Give the exporter the padded global footprint and native lattice angles."""
    grid = config['global_costmap']['global_costmap']['ros__parameters']
    padding = float(grid.get('footprint_padding') or 0.)
    planner = config['planner_server']['ros__parameters']
    lattice = planner.get('GridBasedFrontier', planner['GridBased']).get('lattice_filepath')
    headings = [i * math.tau / 16 for i in range(16)]
    if lattice:
        headings = json.loads(Path(lattice).read_text())['lattice_metadata']['heading_angles']
    points = json.loads(grid.get('footprint') or '[]')
    if points:
        footprint = [float(v) + (math.copysign(padding, v) if v else 0.) for pt in points for v in pt]
    else:
        radius = (float(grid['robot_radius']) + padding) / math.cos(math.pi / 16)
        footprint = [v * radius for i in range(16)
                     for v in (math.cos(i * math.tau / 16), math.sin(i * math.tau / 16))]
    return dict(frontier_footprint=footprint, frontier_heading_angles=list(map(float, headings)))


def parking_geometry(config, settings):
    """Derive task checks from the same runtime geometry as native planning."""
    grid=config['global_costmap']['global_costmap']['ros__parameters']
    padding=float(grid.get('footprint_padding',0.))
    settings['footprint_padding_m']=padding
    # Peer cells are conservatively rasterized by half a cell diagonal.
    settings['parking_peer_clearance_m']=max(float(settings.get('parked_peer_clearance_m',0.)),
                                           2*padding+math.sqrt(.5)*grid['resolution'])
    return json.loads(grid['footprint'])


def configure_peer_costmaps(config, namespace, settings, robots):
    """Mark peer bodies in all navigation views; route preferences stay global."""
    config['bt_navigator']['ros__parameters']['recovery_robot_names'] = list(robots)
    global_map=config['global_costmap']['global_costmap']['ros__parameters']
    xs,ys=zip(*json.loads(global_map['footprint']))
    for key in ('global_costmap','local_costmap','recovery_costmap'):
        if key not in config:continue
        costmap=config[key][key]['ros__parameters']
        plugins=costmap['plugins']
        declared='peer_footprint' in plugins
        index=plugins.index('peer_footprint') if declared else 0
        for plugin in list(plugins):
            if plugin == 'peer_footprint' or plugin.startswith('peer_footprint_'):
                plugins.remove(plugin)
                costmap.pop(plugin,None)
        if not declared or not settings.get('enabled',True):continue
        peers=[r for r in robots if r != namespace.strip('/')]
        for i,peer in enumerate(peers):
            layer='peer_footprint' if i == 0 else 'peer_footprint_'+peer
            plugins.insert(index+i, layer)
            costmap[layer]=dict(plugin='edgeai_navigation::PeerFootprintLayer',
                pose_topic='/cooperative_rescue/peer_pose/'+peer,
                bounds=[min(xs),max(xs),min(ys),max(ys)],padding_m=float(global_map.get('footprint_padding',0.)),
                max_age_s=float(settings.get('max_age_s',.5)),
                path_cost=0)
            if key=='global_costmap':
                costmap[layer].update(
                    body_range_m=float(settings.get('global_body_range_m',1.5)),
                    path_topic='/cooperative_rescue/active_path/'+peer,
                    path_length_m=float(settings.get('global_path_length_m',2.0)),
                    path_radius_m=float(settings.get('global_path_radius_m',.25)),
                    path_cost=int(settings.get('global_path_cost',45)))


def namespaced_config(config, namespace, source_namespace=''):
    namespace=namespace.strip('/')
    if not namespace or '/' in namespace:
        raise ValueError('Expected one robot namespace')
    def visit(value,key=''):
        if isinstance(value,dict):return {k:visit(v,k) for k,v in value.items()}
        if isinstance(value,list):return [visit(v,key) for v in value]
        if isinstance(value,str):
            for frame in ('base_footprint','base_link','odom','camera_optical_frame','lidar_link'):
                if not key.endswith('_topic') and value == ((source_namespace.strip('/')+'/') if source_namespace else '')+frame:
                    return namespace+'/'+frame
            if source_namespace and value.startswith('/'+source_namespace.strip('/')+'/'):
                return '/'+namespace+value[len(source_namespace.strip('/'))+1:]
            if value in ('/tf','/tf_static','/clock') or value.startswith(('/targets/','/joint_mapping/','/cooperative_rescue/')):return value
            if value=='map' or value=='/map':return '/map' if value.startswith('/') else 'map'
            if value.startswith('/') and not value.startswith(('/opt/','/home/','/mnt/')):
                return '/'+namespace+value
        return value
    result=visit(deepcopy(config))
    for name in ('local_costmap','global_costmap'):
        static=result[name][name]['ros__parameters'].get('static_layer')
        if static is not None:static['map_topic']='/map'
    amcl=result['amcl']['ros__parameters']
    amcl.update(map_topic='/map',scan_topic='scan')
    return result
