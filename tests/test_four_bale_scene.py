"""Structural checks against the existing models, plus long-side geometry."""
import copy
import hashlib
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'spear_handling'))
from four_bale_scene import DEFAULT_LAYOUT, material_config, generate_scene, validate_layout
from generate import generate
from geometry import rotate


def canonical_model(node):
    node=copy.deepcopy(node)
    node.attrib.pop('name',None)
    pose=node.find('pose')
    if pose is not None: node.remove(pose)
    for elem in node.iter():
        elem.tail=None
        if elem.text is not None: elem.text=elem.text.strip()
        if elem.tag=='uri' and elem.text and Path(elem.text).is_file():
            elem.text='sha256:'+hashlib.sha256(Path(elem.text).read_bytes()).hexdigest()
    return ET.tostring(node)


class FourBaleLayoutTests(unittest.TestCase):
    def test_original_models_preserved_and_field_supports_target(self):
        cfg=material_config(); layout=json.loads(DEFAULT_LAYOUT.read_text())
        with tempfile.TemporaryDirectory() as d:
            base=Path(d)/'base.sdf'; scene=Path(d)/'scene.sdf'
            generate(cfg,base,sensors=True)
            generate_scene(cfg,layout,scene,sensors=True)
            a=ET.parse(base).getroot().find('world')
            b=ET.parse(scene).getroot().find('world')
            self.assertEqual(canonical_model(a.find("model[@name='simple_tractor']")),canonical_model(b.find("model[@name='simple_tractor']")))
            template=canonical_model(a.find("model[@name='bale_1']"))
            for item in layout['bales']:
                model=b.find(f"model[@name='{item['name']}']")
                self.assertEqual(template,canonical_model(model))
                yaw=float(model.findtext('pose').split()[5])
                normal=rotate([math.cos(yaw/2),0,0,math.sin(yaw/2)],[1,0,0])
                self.assertAlmostEqual(normal[0],0.)
                self.assertAlmostEqual(normal[1],1.)
            ground=b.find("model[@name='ground']/link/collision/geometry/box/size")
            gx,gy,gz=map(float,ground.text.split())
            self.assertEqual([gx,gy],layout['field_size'])
            area=layout['target_area']
            self.assertLess(abs(area['center'][0])+area['size'][0]/2,gx/2)
            self.assertLess(abs(area['center'][1])+area['size'][1]/2,gy/2)
            self.assertEqual(b.findall("model[@name='target_area']/link/collision"),[])

    def test_reference_stagger_and_start(self):
        layout=json.loads(DEFAULT_LAYOUT.read_text())
        b={x['label']:x['position'] for x in layout['bales']}
        self.assertEqual(b['B1'][0],b['B3'][0]); self.assertEqual(b['B2'][0],b['B4'][0])
        self.assertGreater(b['B2'][1],b['B1'][1]); self.assertGreater(b['B4'][1],b['B3'][1])
        self.assertLess(layout['tractor'][0],b['B1'][0]); self.assertLess(layout['tractor'][1],b['B1'][1])

    def test_target_stacks_are_adjacent_without_overlap(self):
        layout=json.loads(DEFAULT_LAYOUT.read_text()); cfg=material_config()
        area=layout['target_area']; left,right=area['slots']
        self.assertEqual(left[1],right[1])
        self.assertAlmostEqual(right[0]-left[0]-cfg['bale']['length'],.10)
        for x,y in area['slots']:
            self.assertLessEqual(abs(x-area['center'][0])+cfg['bale']['length']/2,area['size'][0]/2)
            self.assertLessEqual(abs(y-area['center'][1])+cfg['bale']['width']/2,area['size'][1]/2)

    def test_wrong_approach_side_is_rejected(self):
        layout=json.loads(DEFAULT_LAYOUT.read_text()); layout['bales'][0]['yaw']=0.
        with self.assertRaises(ValueError): validate_layout(layout,material_config())


if __name__=='__main__': unittest.main()
