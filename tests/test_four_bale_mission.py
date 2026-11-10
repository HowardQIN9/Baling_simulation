"""Frame and payload clearance checks for the coordinate-guided mission."""
import math
from pathlib import Path
import sys
import unittest
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT));sys.path.insert(0,str(ROOT/'spear_handling'))
from four_bale_mission import local_pose, footprint_clear, PairTelemetry, coordinate_route, final_scene_metrics
from bale_autonomy.planning import rectangle, connector, Follower
from mission_routes import local_alignment


class MissionTests(unittest.TestCase):
    def test_north_handling_frame_preserves_height_and_rotates_orientation(self):
        q=math.sqrt(.5)
        np.testing.assert_allclose(local_pose([6,10,.45,q,0,0,q]),[10,-6,.45,1,0,0,0],atol=1e-12)

    def test_delivery_clearance_distinguishes_load_and_chassis(self):
        # Adjacent pair with 10 cm edge gap is clear of the carried bale,
        # but an obstacle in the wheel path is not.
        pose=(20.2692,0.,math.pi/2)
        previous=rectangle(17.7308,4.,math.pi/2,.6096,-.6096,1.2192)
        self.assertTrue(footprint_clear(pose,[previous],(4.,0.)))
        collision=rectangle(20.2692,0.,0.,.5,-.5,.5)
        self.assertFalse(footprint_clear(pose,[collision],(4.,0.)))

    def test_cusp_overshoot_stops_instead_of_restarting_reverse(self):
        f=Follower([(0,0,0,-1),(-2,0,0,-1),(-2,0,0,1),(0,0,0,1)])
        v,w,done=f.command((-2.35,0,0),-.2)
        self.assertEqual((v,w,done),(0.,0.,False))
        self.assertEqual(f.section,0)
        f.command((-2.4,0,0),-.01)
        self.assertEqual(f.section,1)

    def test_final_verification_checks_both_pairs_not_only_last_delivery(self):
        cfg={'bale':{'width':1.2192,'length':2.4384,'height':.9144}}
        layout={'planned_pairs':[['b1','b3'],['b2','b4']], 'target_area':{'slots':[[17.7308,4],[20.2692,4]]}}
        poses={};q=math.sqrt(.5)
        for pair,(x,y) in zip(layout['planned_pairs'],layout['target_area']['slots']):
            poses[pair[0]]=[x,y,1.3716,q,0,0,q]
            poses[pair[1]]=[x,y,.4572,q,0,0,q]
        result=final_scene_metrics(cfg,layout,poses)
        self.assertTrue(result['passed'])
        self.assertAlmostEqual(result['minimum_pair_footprint_gap_m'],.1)
        poses['b1'][0]+=.04
        self.assertTrue(final_scene_metrics(cfg,layout,poses)['passed'])
        poses['b1'][0]+=.07
        self.assertFalse(final_scene_metrics(cfg,layout,poses)['passed'])

    def test_custom_field_validator_used_by_connector(self):
        self.assertIsNone(connector((20,0,math.pi/2),(20,8,math.pi/2),1,[]))
        self.assertIsNotNone(connector((20,0,math.pi/2),(20,8,math.pi/2),1,[],pose_validator=lambda p:abs(p[0])<30))
        self.assertIsNone(connector((20,0,math.pi/2),(20,8,math.pi/2),1,[],pose_validator=lambda p:p[1]<4))

    def test_known_coordinate_route_reverses_and_clears_other_bales(self):
        obstacles=[rectangle(x,y,math.pi/2,.6096,-.6096,1.2192) for x,y in [(-6,-5),(-6,7),(6,-2),(6,10)]]
        valid=lambda p:footprint_clear(p,obstacles)
        path,info=coordinate_route((-13,-15,math.pi/2),(-6,-10.04,math.pi/2),valid)
        self.assertIn(-1,[p[3] for p in path])
        self.assertTrue(all(valid(p[:3]) for p in path))
        self.assertTrue(all(abs(p[0]+6)<1e-8 and abs(p[2]-math.pi/2)<1e-8 for p in path[-20:]))
        np.testing.assert_allclose(path[-1][:3],[-6,-10.04,math.pi/2],atol=1e-8)

    def test_small_alignment_does_not_retreat_eight_metres(self):
        start=(-6.01,-10.14,math.pi/2+.009)
        goal=(-6,-10.04,math.pi/2)
        path,info=local_alignment(start,goal,lambda p:True)
        self.assertLessEqual(info['reverse_m'],3.)
        np.testing.assert_allclose(path[-1][:3],goal,atol=1e-8)

    def test_pair_aliases_use_one_immutable_snapshot(self):
        from types import SimpleNamespace
        class Raw:
            def snapshot(self):return ({'material_bale_1':[1],'material_bale_2':[2],'material_bale_4':[4]},
                {'bale_2':[6,-2,.45,1,0,0,0],'bale_4':[6,10,.45,1,0,0,0]},1.,2.)
        mission=SimpleNamespace(pair=['bale_2','bale_4'])
        states,poses,_,_=PairTelemetry(Raw(),mission).snapshot()
        self.assertEqual(states['material_bale_1'],[2])
        self.assertEqual(states['material_bale_2'],[4])
        self.assertEqual(poses['bale_1'][:3],[-2,-6,.45])
        self.assertEqual(poses['bale_2'][:3],[10,-6,.45])

if __name__=='__main__':unittest.main()
