"""Reject geometrically invalid stacks independently of mission completion."""
import json
import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'spear_handling'))
from two_bale_cycle import stack_metrics, stack_ok
from geometry import transform


class StackAcceptanceTests(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads((ROOT/'spear_handling/config.json').read_text())
        self.h = self.cfg['bale']['height']
        self.lower = [8.5, 0., self.h/2, 1., 0., 0., 0.]
        self.upper = [8.5, 0., self.h*1.5, 1., 0., 0., 0.]

    def test_stack_valid_on_ground_and_while_carried(self):
        for dz in (0., .25):
            low, up = self.lower.copy(), self.upper.copy()
            low[2] += dz
            up[2] += dz
            metrics = stack_metrics(self.cfg, up, low)
            self.assertTrue(stack_ok(metrics))
            self.assertAlmostEqual(metrics['lower_bottom_m'], dz)

    def test_shared_carry_tilt_does_not_look_like_stack_sliding(self):
        angle = math.radians(7.)
        self.lower[3:] = [math.cos(angle/2), 0., math.sin(angle/2), 0.]
        self.upper[:3] = transform(self.lower, [.08, 0., self.h])
        self.upper[3:] = self.lower[3:]
        metrics = stack_metrics(self.cfg, self.upper, self.lower)
        self.assertGreater(metrics['world_horizontal_offset_m'], .15)
        self.assertAlmostEqual(metrics['horizontal_offset_m'], .08)
        self.assertTrue(stack_ok(metrics))

    def test_side_by_side_is_not_a_stack(self):
        self.upper[0] += self.cfg['bale']['width']
        self.upper[2] = self.lower[2]
        self.assertFalse(stack_ok(stack_metrics(self.cfg, self.upper, self.lower)))

    def test_floating_or_interpenetrating_bale_is_rejected(self):
        for dz in (-.10, .10):
            up = self.upper.copy()
            up[2] += dz
            self.assertFalse(stack_ok(stack_metrics(self.cfg, up, self.lower)))

    def test_tipped_upper_bale_is_rejected(self):
        angle = math.radians(12)
        self.upper[3:] = [math.cos(angle/2), 0., math.sin(angle/2), 0.]
        self.assertFalse(stack_ok(stack_metrics(self.cfg, self.upper, self.lower)))


if __name__ == '__main__':
    unittest.main()
