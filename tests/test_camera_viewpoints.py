"""Regression cases for cropped markers; run explicitly with the test suite."""
import math
import unittest
import numpy as np
from edgeai_autonomy.viewpoints import marker_framing, camera_observation_goals


def camera(pitch):
    a=math.radians(pitch);c,s=math.cos(a),math.sin(a)
    base_from_optical=np.eye(4)
    base_from_optical[:3,:3]=np.array([[c,0,-s],[0,1,0],[s,0,c]]) @ np.array([[0,0,1],[-1,0,0],[0,-1,0]])
    base_from_optical[:3,3]=[.175,0,.1]
    return {'K':np.array([[554.,0,320],[0,554.,240],[0,0,1]]),'width':640,'height':480,
            'base_from_optical':base_from_optical}


class CameraViewpointTests(unittest.TestCase):
    def test_close_marker_is_cropped_with_horizontal_camera(self):
        hint={'id':1,'position':[1.,0.,.35],'normal':[-1.,0.,0.]}
        self.assertFalse(marker_framing((.25,0,0),hint,camera(0))['visible'])
        self.assertTrue(marker_framing((.25,0,0),hint,camera(15))['visible'])
        self.assertFalse(marker_framing((.45,0,0),hint,camera(15))['visible'])

    def test_viewpoint_requires_clear_sight_line_and_full_image(self):
        grid=np.zeros((100,100),dtype=int);grid[[0,-1],:]=100;grid[:,[0,-1]]=100
        hint={'id':1,'position':[3.,2.,.35],'normal':[-1.,0.,0.]}
        goals=camera_observation_goals(grid,.05,(0,0),(1.5,2.),[],[hint],camera(15))
        self.assertTrue(goals)
        self.assertTrue(all(g['predicted_framing']['visible'] for g in goals))
        grid[:,47:50]=100
        self.assertFalse(camera_observation_goals(grid,.05,(0,0),(1.5,2.),[],[hint],camera(15)))


if __name__=='__main__':unittest.main()
