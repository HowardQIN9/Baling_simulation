"""Measured coordinates, reference invariants and independent articulation."""
import copy
import json
import math
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from loader_model.geometry import DATA,ROOT,resolve_frames,apply_calibration,calibration_report,transform
from loader_model.calibrate import calibrated_text


class CalibrationTests(unittest.TestCase):
    def setUp(self):
        self.model=ET.parse(ROOT/'worlds/simple_tractor.sdf').getroot().find("world/model[@name='simple_tractor']")
        self.data=json.loads(DATA.read_text())

    def test_field_points_survive_round_trip(self):
        frames=resolve_frames(self.model)
        for name,xz in self.data['measured_points_xz_m'].items():
            point=np.linalg.inv(frames['vehicle_reference'])@frames['loader_pin_'+name][:,3]
            np.testing.assert_allclose(point[:3],[xz[0],0,xz[1]],atol=2e-11)
        np.testing.assert_allclose(frames['loader_boom'][:3,3],[.5992,0,1.9202],atol=1e-11)

    def test_text_generator_does_not_duplicate_frames(self):
        once,_=calibrated_text((ROOT/'worlds/simple_tractor.sdf').read_text())
        twice,_=calibrated_text(once)
        m=ET.fromstring(twice).find("world/model[@name='simple_tractor']")
        names=[f.get('name') for f in m.findall('frame')]
        self.assertEqual(len(names),len(set(names)))
        self.assertEqual(ET.tostring(ET.fromstring(once)),ET.tostring(ET.fromstring(twice)))

    def test_reference_preserves_axles_and_chassis(self):
        frames=resolve_frames(self.model)
        np.testing.assert_allclose(frames['chassis'][:3,3],[0,0,1.05])
        midpoint=(frames['rear_left_wheel'][:3,3]+frames['rear_right_wheel'][:3,3])/2
        np.testing.assert_allclose(frames['vehicle_reference'][:3,3],[midpoint[0],midpoint[1],0])
        np.testing.assert_allclose(frames['front_left_wheel'][:3,3],[1.321,.95,.68])

    def test_reapplication_leaves_tractor_and_contact_parameters_unchanged(self):
        def invariants(m):
            return [ET.tostring(n) for n in m if n.get('name') not in ('loader_mount','loader_boom','bale_sim::LoaderCylinderVisuals','vehicle_reference') and not n.get('name','').startswith('loader_pin_')]
        before=invariants(self.model)
        apply_calibration(self.model)
        self.assertEqual(before,invariants(self.model))
        self.assertEqual(len(self.model.findall("frame[@name='vehicle_reference']")),1)

    def test_lengths_are_not_silently_reconciled_or_used_as_stroke(self):
        report=calibration_report(self.data)
        self.assertAlmostEqual(report['lift']['coordinate_length_m'],.9189665989577642)
        self.assertAlmostEqual(report['tilt']['coordinate_length_m'],1.3810095039499184)
        self.assertNotEqual(report['lift']['coordinate_length_m'],report['lift']['direct_length_m'])
        plugin=self.model.find("plugin[@name='bale_sim::LoaderCylinderVisuals']")
        for c in plugin.findall('cylinder'):
            self.assertEqual(float(c.findtext('barrel_length')),self.data['measured_barrel_lengths_m'][c.get('name')])
            self.assertIsNone(c.find('stroke'))

    def test_lowered_pin_configuration_and_independent_tilt(self):
        frames=resolve_frames(self.model)
        plugin=self.model.find("plugin[@name='bale_sim::LoaderCylinderVisuals']")
        for c in plugin.findall('cylinder'):
            base=frames[c.findtext('base_link')]@np.array([*map(float,c.findtext('base_pin').split()),1.])
            end=frames[c.findtext('rod_link')]@np.array([*map(float,c.findtext('rod_pin').split()),1.])
            self.assertAlmostEqual(float(np.linalg.norm(end[:3]-base[:3])),calibration_report(self.data)[c.get('name')]['coordinate_length_m'],places=10)
        carrier=frames['attachment_carrier'];boom=frames['loader_boom']
        relative=np.linalg.inv(boom)@carrier
        moved=boom@relative@transform([0,0,0,0,-.2,0])
        np.testing.assert_allclose(moved[:3,3],carrier[:3,3])
        self.assertGreater(float(np.linalg.norm(moved[:3,:3]-carrier[:3,:3])),.1)
        self.assertEqual(self.model.find("joint[@name='attachment_tilt_joint']").get('type'),'revolute')


if __name__=='__main__':unittest.main()
