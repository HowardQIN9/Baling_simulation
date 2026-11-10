"""Check measured-geometry path correction against finite rigid-body motion."""
import math
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'spear_handling'))
from insertion_experiment import boom_jacobian, approach_speed, StableWindow, operator_valves, startup_missing
from loader_model.geometry import ROOT, resolve_frames


class InsertionGeometryTests(unittest.TestCase):
    def test_path_jacobian_matches_measured_rigid_rotation(self):
        frames = resolve_frames(ET.parse(ROOT/'worlds/simple_tractor.sdf').getroot().find("world/model[@name='simple_tractor']"))
        dx, dz = (float(frames['attachment_carrier'][i,3]-frames['loader_boom'][i,3]) for i in (0,2))
        # Independent finite difference of transformed hinge positions.
        for q in (0., .05, .15, .3):
            for angle in (0., -math.radians(3), -math.radians(8)):
                slope = math.tan(angle)
                def coordinate(q):
                    x = dx*math.cos(q)-dz*math.sin(q)
                    z = dx*math.sin(q)+dz*math.cos(q)
                    return z-slope*x
                h = 1e-6
                measured = (coordinate(q+h)-coordinate(q-h))/(2*h)
                self.assertAlmostEqual(boom_jacobian(dx,dz,q,slope), measured, places=8)
                self.assertGreater(measured, .5)

    def test_downward_path_compensation_reduces_lift(self):
        slope = math.tan(math.radians(-3))
        j = boom_jacobian(2.2580311733, -1.7125915081, .06, slope)
        self.assertLess(slope*.5/j, 0.)
        self.assertAlmostEqual(boom_jacobian(2.2580311733,-1.7125915081,0.,0.),2.2580311733)


class InsertionControlTests(unittest.TestCase):
    def test_shallow_approach_brakes_before_contact_waypoint(self):
        # Integrate the same acceleration-limited command from 0.6 m away.
        remaining, speed, dt = .6, 0., .02
        while remaining > .005:
            requested = approach_speed(remaining, .5)
            speed += max(-.15*dt, min(.15*dt, requested-speed))
            remaining -= speed*dt
        self.assertLess(speed, .01)
        self.assertEqual(approach_speed(-.1, .5), 0.)

    def test_stability_requires_continuous_window(self):
        window = StableWindow(1.5)
        self.assertFalse(window.update(0., True))
        self.assertFalse(window.update(1., True))
        self.assertFalse(window.update(1.4, False))
        self.assertFalse(window.update(2., True))
        self.assertFalse(window.update(3., True))
        self.assertTrue(window.update(3.5, True))

    def test_driving_and_waiting_always_use_neutral_valves(self):
        for phase in ('engage', 'settle', 'insert', 'hold', 'preload_hold'):
            for force in (-1000., 0., 300., 4000.):
                self.assertEqual(operator_valves(phase, force, 300., .2, -.2), (0., 0.))

    def test_only_parked_preload_lowers_boom_and_never_corrects_tilt(self):
        self.assertEqual(operator_valves('preload', 0., 300., .2, .2), (-.06, 0.))
        self.assertEqual(operator_valves('preload', 299., 300.), (-.06, 0.))
        self.assertEqual(operator_valves('preload', 300., 300.), (0., 0.))
        self.assertEqual(operator_valves('preload', 4000., 300.), (0., 0.))
        # Once threshold has been reached, relaxation must not restart lowering.
        self.assertEqual(operator_valves('preload_hold', 0., 300.), (0., 0.))
        self.assertEqual(operator_valves('insert', 0., 300.), (0., 0.))

    def test_alignment_still_accepts_position_control_commands(self):
        self.assertEqual(operator_valves('align', 0., 300., .12, -.08), (.12, -.08))


class StartupTests(unittest.TestCase):
    def test_reports_exact_missing_channels_and_stale_clock(self):
        missing = startup_missing({'lift': []}, {'bale_1': []}, {'drive': True, 'tilt': False}, None, 0., 10.)
        self.assertIn('state:material', missing)
        self.assertIn('pose:attachment_carrier', missing)
        self.assertIn('command:tilt', missing)
        self.assertIn('fresh_simulation_telemetry', missing)
        self.assertNotIn('command:drive', missing)

    def test_complete_but_old_snapshot_is_not_ready(self):
        states = dict.fromkeys(('lift','tilt','material','contact'), [])
        poses = dict.fromkeys(('bale_1','bale_2','simple_tractor','attachment_carrier'), [])
        links = dict(drive=True, lift=True, tilt=True)
        self.assertEqual(startup_missing(states, poses, links, 1., 9.9, 10.), [])
        self.assertEqual(startup_missing(states, poses, links, 1., 1., 10.), ['fresh_simulation_telemetry'])


if __name__ == '__main__':
    unittest.main()
