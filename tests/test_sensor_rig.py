"""Check dynamic camera transforms, paired calibration and audit depth semantics."""
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'spear_handling'))
from sensor_rig import install_rig,camera_world_matrix,visible_bale_pixels,CANDIDATES
from four_bale_scene import material_config
from generate import generate


class SensorRigTests(unittest.TestCase):
    def test_registered_streams_and_fixed_roof_world_pose(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'world.sdf';generate(material_config(),path,sensors=True)
            cameras=install_rig(path)
            model=ET.parse(path).getroot().find("world/model[@name='simple_tractor']")
            for name,camera in cameras.items():
                pair=[model.find(f"link[@name='{camera['parent']}']/sensor[@name='audit_{name}_{k}']") for k in ['rgb','depth']]
                self.assertEqual(pair[0].findtext('pose'),pair[1].findtext('pose'))
                self.assertEqual(pair[0].findtext('camera/horizontal_fov'),pair[1].findtext('camera/horizontal_fov'))
            # Turning the tractor 90 degrees rotates fixed extrinsics and translation.
            root=[10,20,0,math.sqrt(.5),0,0,math.sqrt(.5)]
            matrix=camera_world_matrix(cameras['roof_right'],{'simple_tractor':root})
            x,y,z=CANDIDATES['roof_right']['pose_model'][:3]
            np.testing.assert_allclose(matrix[:3,3],[10-y,20+x,z],atol=1e-9)

    def test_fork_camera_follows_actual_carrier_not_vehicle(self):
        camera=dict(parent='attachment_carrier',pose_parent=[1,0,.5,0,0,0])
        root=[0,0,0,1,0,0,0]
        a=camera_world_matrix(camera,{'simple_tractor':root,'attachment_carrier':[3,4,2,1,0,0,0]})
        b=camera_world_matrix(camera,{'simple_tractor':root,'attachment_carrier':[3,4,3,math.sqrt(.5),0,math.sqrt(.5),0]})
        np.testing.assert_allclose(a[:3,3],[4,4,2.5])
        np.testing.assert_allclose(b[:3,3],[3.5,4,2],atol=1e-9)

    def test_only_rendered_bale_surface_is_counted(self):
        cfg=material_config()
        camera=dict(parent='chassis',parent_at_zero=np.eye(4).tolist(),pose_parent=[0]*6,near=.1,far=30,fx=1,fy=1,cx=0,cy=0)
        poses={'simple_tractor':[0,0,0,1,0,0,0],'bale_1':[3,0,0,1,0,0,0]}
        near=3-cfg['bale']['width']/2
        self.assertEqual(visible_bale_pixels(np.array([[near]]),camera,poses,cfg)['bale_1']['surface_pixels'],1)
        # A nearer occluder and an invalid return must not become a visible bale.
        for depth in (1.,float('inf'),float('nan')):
            self.assertEqual(visible_bale_pixels(np.array([[depth]]),camera,poses,cfg)['bale_1']['surface_pixels'],0)


if __name__=='__main__':unittest.main()
