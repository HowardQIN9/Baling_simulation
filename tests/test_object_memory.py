"""Identity persistence, timestamp alignment and patrol clearance regressions."""
import json
import math
from pathlib import Path
import sys
import unittest
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT/'spear_handling'))
from bale_autonomy.object_memory import BaleMemory
from bale_autonomy.perception import wrap_axis
from bale_autonomy.planning import rectangle, polygon_gap, MAX_CURVATURE
from observation_experiment import interpolate_pose, patrol_path


def detection(x=0., y=0., yaw=0.):
    return dict(position_world=[x,y,.45], yaw_world=yaw, position_std_m=.05)


class ObjectMemoryTests(unittest.TestCase):
    def test_confirmation_needs_time_not_camera_count(self):
        m=BaleMemory()
        for camera in ['front','left','right']: m.update([detection()],0.,camera,'out')
        self.assertFalse(m.tracks['M01']['confirmed'])
        m.update([detection()],.2,'front','out')
        m.update([detection()],.4,'front','out')
        self.assertTrue(m.tracks['M01']['confirmed'])

    def test_persistent_id_and_revisit(self):
        m=BaleMemory()
        for t in [0.,.2,.4]:m.update([detection()],t,'front','out')
        m.update([],20.,'front','return')
        self.assertEqual(m.snapshot(20.)[0]['visibility'],'remembered')
        self.assertEqual(m.update([detection(.1)],21.,'right','return'),{0:'M01'})
        self.assertEqual(m.tracks['M01']['reobservations'],1)
        self.assertEqual(len(m.tracks),1)

    def test_swapped_detection_order_and_axis_sign(self):
        m=BaleMemory()
        m.update([detection(0,yaw=math.radians(89)),detection(4)],0,'front','out')
        ids=m.update([detection(4.1),detection(.1,yaw=math.radians(-89))],.2,'front','out')
        self.assertEqual(ids,{0:'M02',1:'M01'})
        self.assertLess(abs(wrap_axis(m.tracks['M01']['yaw_world']-math.pi/2)),math.radians(2))

    def test_no_assumed_object_count_and_tentatives_expire(self):
        m=BaleMemory()
        obs=[detection(i*3.) for i in range(5)]
        m.update(obs,0,'front','out')
        self.assertEqual(len(m.tracks),5)
        m.update([],9.,'front','out')
        self.assertEqual(m.tracks,{})

    def test_reject_unreliable_observations(self):
        m=BaleMemory()
        obs=[dict(detection(),position_std_m=.3),detection(float('nan'))]
        self.assertEqual(m.update(obs,0.,'front','out'),{})
        self.assertFalse(m.tracks)


class ObservationGeometryTests(unittest.TestCase):
    def test_interpolate_translation_and_rotation_without_extrapolation(self):
        history=[(1.,[0.,0.,0.,1.,0.,0.,0.]),(1.1,[2.,0.,0.,math.sqrt(.5),0.,0.,math.sqrt(.5)])]
        pose=interpolate_pose(history,1.05)
        np.testing.assert_allclose(pose[:3],[1,0,0],atol=1e-9)
        np.testing.assert_allclose(pose[3:],[math.cos(math.pi/8),0,0,math.sin(math.pi/8)],atol=1e-9)
        self.assertIsNone(interpolate_pose(history,.9))
        self.assertIsNone(interpolate_pose(history,1.2))
        self.assertIsNone(interpolate_pose([(1.,history[0][1]),(2.,history[1][1])],1.5))

    def test_default_route_clears_bales_and_field_with_vehicle_footprint(self):
        # Layout truth is used exclusively by this offline clearance test.
        layout=json.loads((ROOT/'spear_handling/four_bale_layout.json').read_text())
        path,phases,bends=patrol_path(layout['tractor'])
        self.assertLessEqual(max(abs(bends)),MAX_CURVATURE)
        self.assertEqual(set(phases),{'left_outbound','turn_top','middle_return','turn_bottom','right_revisit'})
        obstacles=[rectangle(*b['position'],b['yaw'],.6096,-.6096,1.2192) for b in layout['bales']]
        for p in path:
            body=rectangle(*p[:3],5.2,-2.3,1.55)
            self.assertTrue(np.all(np.abs(body)<29.5))
            self.assertTrue(all(polygon_gap(body,b)>.5 for b in obstacles))


if __name__=='__main__':unittest.main()
