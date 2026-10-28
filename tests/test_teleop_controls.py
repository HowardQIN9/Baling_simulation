import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from teleop_controls import Controls


class TeleopTests(unittest.TestCase):
    def test_ramps_and_steering_curvature_at_low_speed(self):
        c=Controls()
        for _ in range(8): c.key('w'); c.key('a'); c.key('u')
        speed,yaw,lift,_,_=c.step(.05)
        self.assertLessEqual(speed,.0150001)
        self.assertLessEqual(c.value['steering'],.0100001)
        self.assertLessEqual(lift,.0250001)
        self.assertLess(abs(yaw),.001)
        for _ in range(100): c.step(.05)
        self.assertAlmostEqual(c.value['speed'],.4)
        self.assertAlmostEqual(c.value['steering'],.32)
        c.key('c'); c.step(.05)
        self.assertGreater(c.value['steering'],0.)

    def test_stop_clears_targets_and_commands(self):
        c=Controls()
        for key in 'wauip': c.key(key)
        for _ in range(10): c.step(.05)
        c.key(' ')
        self.assertEqual(c.step(.05),(0.,0.,0.,0.,0.))
        c.step(.05)
        self.assertTrue(all(v==0 for v in c.target.values()))

    def test_spear_ignores_grip_and_neutral_holds_drive(self):
        c=Controls();c.key('p',True);self.assertEqual(c.target['grip'],0.)
        for key in 'wui': c.key(key)
        c.step(.05);c.key('n')
        self.assertEqual(c.value['lift'],0.)
        self.assertGreater(c.target['speed'],0.)


if __name__=='__main__': unittest.main()
