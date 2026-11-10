import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'spear_handling'))
from recovery import SlipMonitor, RecoveryAgent


class RecoveryTests(unittest.TestCase):
    def test_progress_and_direction(self):
        for direction in (1, -1):
            m = SlipMonitor()
            m.update(0, 0, 0, .4, direction)
            self.assertFalse(m.update(1, direction*.1, 0, .4+direction*.1, direction)['slip'])
            m.reset()
            m.update(0, 0, 0, .4, direction)
            self.assertTrue(m.update(1, direction*.1, direction*.09, .4+direction*.01, direction)['slip'])

    def test_stationary_and_short_window_do_not_trigger(self):
        m = SlipMonitor()
        m.update(0, 0, 0, .4, 1)
        self.assertFalse(m.update(.2, .1, .1, .4, 1)['slip'])
        m.reset()
        m.update(0, 0, 0, .4, 1)
        self.assertFalse(m.update(1, 0, 0, .4, 1)['slip'])

    def trigger(self, a):
        a.tick(0, 0, 0, .4, 1, .1, .1, 0, .35, .4, True)
        self.assertEqual(a.tick(1, .1, .1, .4, 1, .1, .1, 0, .35, .4, True), (0., 0.))
        self.assertEqual(a.state, 'brake')

    def test_stop_press_neutral_retry_and_assess(self):
        a = RecoveryAgent()
        self.trigger(a)
        # Must not lower while moving, even after a long wait.
        self.assertEqual(a.tick(2, .1, .1, .4, 1, .1, 0, 0, .35, .4, True), (0., 0.))
        for t in (3, 4):
            a.tick(t, .1, .1, .4, 1, 0, 0, 0, .35, .4, True)
        self.assertEqual(a.state, 'press')
        self.assertEqual(a.tick(4.1, .1, .1, .4, 1, 0, 0, 50, .349, .4, True), (0., -.06))
        self.assertEqual(a.tick(5, .1, .1, .4, 1, 0, 0, 350, .345, .4, True), (0., 0.))
        self.assertEqual(a.state, 'neutral')
        a.tick(6, .1, .1, .4, 1, 0, 0, 100, .345, .4, True)
        a.tick(7, .1, .1, .4, 1, 0, 0, 100, .345, .4, True)
        a.tick(8, .2, .1, .5, 1, .1, .1, 100, .345, .5, True)
        self.assertTrue(a.events[-1]['progress_restored'])

    def test_support_and_force_budget(self):
        for supported, force, reason in [(False, 0, 'recovery_support_missing'), (True, 1100, 'recovery_force_budget_exhausted')]:
            a = RecoveryAgent()
            self.trigger(a)
            for t in (2, 3):
                a.tick(t, .1, .1, .4, 1, 0, 0, force, .35, .4, supported)
            self.assertEqual(a.failure, reason)

    def test_drop_limit_and_retry_limit(self):
        a = RecoveryAgent(attempts=1)
        self.trigger(a)
        for t in (2, 3):
            a.tick(t, .1, .1, .4, 1, 0, 0, 0, .35, .4, True)
        self.assertEqual(a.tick(4, .1, .1, .4, 1, 0, 0, 0, .28, .4, True), (0., 0.))
        self.assertEqual(a.failure, 'recovery_press_limit')
        b = RecoveryAgent(attempts=1)
        b.attempts = 1
        b.tick(0, 0, 0, .4, 1, .1, .1, 0, .35, .4, True)
        b.tick(1, .1, .1, .4, 1, .1, .1, 0, .35, .4, True)
        self.assertEqual(b.failure, 'recovery_exhausted')

    def test_boom_lower_limit_is_reported(self):
        a = RecoveryAgent()
        self.trigger(a)
        for t in (2, 3):
            a.tick(t, .1, .1, .4, 1, 0, 0, 0, .35, .4, True)
        self.assertEqual(a.tick(4, .1, .1, .4, 1, 0, 0, 0, .35, .4, True, 0.), (0., 0.))
        self.assertEqual(a.failure, 'recovery_boom_lower_limit')

    def test_actions_route_only_one_valve(self):
        self.assertEqual(RecoveryAgent(action='boom').valves(-.06), (-.06, 0.))
        self.assertEqual(RecoveryAgent(action='tilt').valves(-.06), (0., -.06))
        self.assertEqual(RecoveryAgent(action='tilt').valves(0.), (0., 0.))

    def test_tilt_recovery_respects_angle_budget_not_boom_limit(self):
        a = RecoveryAgent(action='tilt')
        self.trigger(a)
        for t in (2, 3):
            a.tick(t, .1, .1, .4, 1, 0, 0, 0, .35, .4, True, 0., -.1)
        self.assertEqual(a.tick(3.1, .1, .1, .4, 1, 0, 0, 0, .35, .4, True, 0., -.11), (0., -.06))
        self.assertEqual(a.tick(4, .1, .1, .4, 1, 0, 0, 0, .34, .4, True, 0., -.16), (0., 0.))
        self.assertEqual(a.failure, 'recovery_tilt_limit')

    def test_targets_increase_even_when_force_relaxes_between_retries(self):
        a = RecoveryAgent(step=2000., cap=6000., attempts=5)
        for i, expected in enumerate((2000., 4000., 6000.)):
            t, x = 6.*i, .1*i
            a.tick(t, x, x, .4, 1, .1, .1, 0, .35, .4, True)
            a.tick(t+1, x+.1, x+.1, .4, 1, .1, .1, 0, .35, .4, True)
            for dt in (2, 3):
                a.tick(t+dt, x+.1, x+.1, .4, 1, 0, 0, 0, .35, .4, True)
            self.assertEqual(a.target, expected)
            a.tick(t+3.1, x+.1, x+.1, .4, 1, 0, 0, expected, .345, .4, True)
            a.tick(t+4.2, x+.1, x+.1, .4, 1, 0, 0, 0, .345, .4, True)
            self.assertEqual(a.state, 'drive')
        # Exhausting a force target cannot be reset by relaxation to zero.
        a.tick(18, .3, .3, .4, 1, .1, .1, 0, .35, .4, True)
        a.tick(19, .4, .4, .4, 1, .1, .1, 0, .35, .4, True)
        for t in (20, 21):
            a.tick(t, .4, .4, .4, 1, 0, 0, 0, .35, .4, True)
        self.assertEqual(a.failure, 'recovery_force_budget_exhausted')

    def test_extended_five_level_trial(self):
        a = RecoveryAgent(step=2000., cap=10000., attempts=5)
        for i in range(5):
            t, x = 6.*i, .1*i
            a.tick(t, x, x, .4, 1, .1, .1, 0, .35, .4, True)
            a.tick(t+1, x+.1, x+.1, .4, 1, .1, .1, 0, .35, .4, True)
            for dt in (2, 3):
                a.tick(t+dt, x+.1, x+.1, .4, 1, 0, 0, 0, .35, .4, True)
            expected = 2000.*(i+1)
            self.assertEqual(a.target, expected)
            a.tick(t+3.1, x+.1, x+.1, .4, 1, 0, 0, expected, .345, .4, True)
            a.tick(t+4.2, x+.1, x+.1, .4, 1, 0, 0, 0, .345, .4, True)
        a.tick(30, .5, .5, .4, 1, .1, .1, 0, .35, .4, True)
        a.tick(31, .6, .6, .4, 1, .1, .1, 0, .35, .4, True)
        self.assertEqual(a.failure, 'recovery_exhausted')

    def test_partial_retreat_uses_relative_depth_then_stops_before_press(self):
        a = RecoveryAgent(retreat_fraction=.5)
        self.trigger(a)
        for t in (2, 3):
            a.tick(t, .1, .1, .4, 1, 0, 0, 0, .35, .4, True)
        self.assertEqual(a.state, 'retreat')
        self.assertEqual(a.retreat_goal, .2)
        # Vehicle and bale backing together is not successful retraction.
        self.assertEqual(a.tick(4, .05, .05, .4, 1, .05, -.05, 0, .35, .4, True), (-1., 0.))
        self.assertEqual(a.tick(5, -.1, .1, .201, 1, .05, -.05, 0, .35, .2, True), (0., 0.))
        self.assertEqual(a.state, 'retreat_brake')
        for t in (6, 7, 7.1):
            a.tick(t, -.1, .1, .201, 1, 0, 0, 0, .35, .2, True)
        self.assertEqual(a.state, 'press')
        self.assertTrue(a.retracted)

    def test_partial_retreat_keeps_minimum_depth_or_reports_too_shallow(self):
        a = RecoveryAgent(retreat_fraction=.5)
        self.trigger(a)
        for t in (2, 3):
            a.tick(t, .1, .1, .06, 1, 0, 0, 0, .35, .06, True)
        self.assertEqual(a.retreat_goal, .04)
        b = RecoveryAgent(retreat_fraction=.5)
        self.trigger(b)
        for t in (2, 3):
            b.tick(t, .1, .1, .041, 1, 0, 0, 0, .35, .041, True)
        self.assertEqual(b.failure, 'recovery_too_shallow_to_retreat')

    def test_deep_partial_retreat_stays_inside_travel_budget(self):
        a = RecoveryAgent(retreat_fraction=.5)
        self.trigger(a)
        for t in (2, 3):
            a.tick(t, .1, .1, .65, 1, 0, 0, 0, .35, .65, True)
        self.assertAlmostEqual(a.retreat_goal, .45)
