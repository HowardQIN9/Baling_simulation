"""Non-ROS checks for frame conversions and actual scene geometry."""
import math
from pathlib import Path
import sys
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from core import IDENTITY, compose, relative, rotate, box_edges, finite_pose


class FrameTests(unittest.TestCase):
    def assertPose(self, a, b):
        for x, y in zip(a, b):
            self.assertAlmostEqual(x, y, places=10)

    def test_moving_parent_composition(self):
        parent = (3., 4., 1., 0., 0., math.sin(.4), math.cos(.4))
        link = (2., 0., .3, 0., math.sin(.2), 0., math.cos(.2))
        self.assertPose(relative(parent, compose(parent, link)), link)

    def test_optical_axes(self):
        optical_in_body = (-.5, .5, -.5, .5)
        self.assertPose(rotate(optical_in_body, (0.,0.,1.)), (1.,0.,0.))
        self.assertPose(rotate(optical_in_body, (1.,0.,0.)), (0.,-1.,0.))
        self.assertPose(rotate(optical_in_body, (0.,1.,0.)), (0.,0.,-1.))

    def test_box_edges(self):
        edges = box_edges((1.2192,2.4384,.9144))
        self.assertEqual(len(edges),24)
        for a,b in zip(edges[::2],edges[1::2]):
            self.assertEqual(sum(x!=y for x,y in zip(a,b)),1)

    def test_invalid_pose(self):
        self.assertTrue(finite_pose(IDENTITY))
        self.assertFalse(finite_pose((float('nan'),*IDENTITY[1:])))
        self.assertFalse(finite_pose((0.,)*7))


if __name__ == '__main__':
    unittest.main()
