"""Image-framing checks using camera calibration, TF and visual marker hints."""
import math
import numpy as np
from scipy.ndimage import distance_transform_edt
from .geometry import planning_position, axle_candidates, incremental_goals


def marker_framing(pose, hint, camera, marker_size=.16, margin_px=24):
    x,y,heading=pose
    c,s=math.cos(heading),math.sin(heading)
    base=np.array([[c,-s,0,x],[s,c,0,y],[0,0,1,0],[0,0,0,1.]])
    optical_from_map=np.linalg.inv(base @ camera['base_from_optical'])
    center=np.asarray(hint['position'],dtype=float)
    normal=np.asarray(hint['normal'],dtype=float)
    length=np.linalg.norm(normal[:2])
    if length < .7:return {'visible':False,'reason':'invalid_marker_normal'}
    right=np.array([-normal[1],normal[0],0.])/length
    up=np.array([0.,0.,1.])
    def project(side):
        corners=np.array([center+side/2*(a*right+b*up) for a,b in [(-1,1),(1,1),(1,-1),(-1,-1)]])
        points=(optical_from_map @ np.c_[corners,np.ones(4)].T).T[:,:3]
        if np.any(points[:,2]<=.1):return None
        pixels=(camera['K'] @ points.T).T
        return pixels[:,:2]/pixels[:,2:3]
    # Include the white border, not just the black marker square.
    outer=project(marker_size+2*.03);black=project(marker_size)
    if outer is None:return {'visible':False,'reason':'behind_or_too_close'}
    framed=bool(np.all((outer[:,0]>=margin_px)&(outer[:,0]<camera['width']-margin_px)
                       &(outer[:,1]>=margin_px)&(outer[:,1]<camera['height']-margin_px)))
    min_side=float(np.min(np.linalg.norm(np.roll(black,-1,axis=0)-black,axis=1)))
    return {'visible':framed and min_side>=26.,'reason':'ok' if framed and min_side>=26. else 'cropped_or_small',
            'min_black_side_px':min_side,'outer_corners_px':outer.tolist()}


def camera_observation_goals(data,resolution,origin,robot,visited,hints,camera,
                             clearance=.32,blocked_goals=(),marker_size=.16,segment_length=.9,axle_offset=0.):
    grid=np.asarray(data);safe=distance_transform_edt((grid>=0)&(grid<=25))*resolution>=clearance
    yy,xx=np.where(safe)
    if not len(xx):return []
    wx=origin[0]+(xx+.5)*resolution;wy=origin[1]+(yy+.5)*resolution
    rx,ry=planning_position(robot,axle_offset)
    nearest=int(np.argmin((wx-rx)**2+(wy-ry)**2));seed=(int(yy[nearest]),int(xx[nearest]))
    candidates=[]
    for hint in hints:
        center=np.asarray(hint['position'][:2]);normal=np.asarray(hint['normal'][:2]);norm=np.linalg.norm(normal)
        if norm<.7:continue
        normal=normal/norm;dx=wx-center[0];dy=wy-center[1];distance=np.hypot(dx,dy)
        front=(dx*normal[0]+dy*normal[1])/np.maximum(distance,.001)
        # Search both sides of the normal; a wall may block the straight approach.
        step=max(1,round(.15/resolution))
        indices=np.where((distance>=.55)&(distance<=2.)&(front>=.4)&(xx%step==0)&(yy%step==0))[0]
        for i in indices:
            x,y=float(wx[i]),float(wy[i])
            if any(math.hypot(x-v[0],y-v[1])<.3 for v in visited):continue
            heading=math.atan2(center[1]-y,center[0]-x)
            frame=marker_framing((x,y,heading),hint,camera,marker_size)
            if not frame['visible']:continue
            # Reject sight lines crossing occupied or unknown cells, excluding
            # the last 15 cm occupied by the target's own stand/board.
            c,s=math.cos(heading),math.sin(heading);offset=camera['base_from_optical'][:2,3]
            start=np.array([x+c*offset[0]-s*offset[1],y+s*offset[0]+c*offset[1]])
            length=np.linalg.norm(center-start)
            line=start+np.linspace(0,max(0,1-.15/length),max(2,math.ceil(length/resolution*2)))[:,None]*(center-start)
            cells=np.floor((line-np.asarray(origin))/resolution).astype(int)
            if np.any((cells[:,0]<0)|(cells[:,0]>=grid.shape[1])|(cells[:,1]<0)|(cells[:,1]>=grid.shape[0])):continue
            values=grid[cells[:,1],cells[:,0]]
            if np.any((values<0)|(values>25)):continue
            candidates.append({'x':x,'y':y,'yaw':heading,'hint_id':hint['id'],
                'score':float(front[i])/(.5+math.hypot(x-robot[0],y-robot[1])),
                'predicted_framing':frame})
    candidates=axle_candidates(candidates,axle_offset)
    return incremental_goals(safe,seed,resolution,origin,robot,blocked_goals,candidates,minimum_travel=0.,segment_length=segment_length,axle_offset=axle_offset)
