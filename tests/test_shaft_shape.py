"""Independent volume, topology and dimensional checks for the elliptical fork."""
import copy
import json
import math
from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'spear_handling'))
from shaft_shape import mass_properties, mesh_data
from generate import validate_config


class EllipticalShaftTests(unittest.TestCase):
    def setUp(self):
        self.cfg=json.loads((Path(__file__).resolve().parents[1]/'spear_handling/config.json').read_text())
        self.a=self.cfg['attachment']

    def test_closed_mesh_dimensions_volume_and_winding(self):
        vertices,faces=mesh_data(self.a)
        edges={};volume=0.
        for i,j,k in faces:
            a,b,c=(vertices[n] for n in (i,j,k))
            volume+=(a[0]*(b[1]*c[2]-b[2]*c[1])+a[1]*(b[2]*c[0]-b[0]*c[2])+a[2]*(b[0]*c[1]-b[1]*c[0]))/6
            for edge in ((i,j),(j,k),(k,i)):edges[edge]=edges.get(edge,0)+1
        for (i,j),count in edges.items():
            self.assertEqual(count,1)
            self.assertEqual(edges.get((j,i)),1)
        self.assertGreater(volume,0)
        mass,center,inertia=mass_properties(self.a)
        self.assertLess(abs(volume-mass/self.a['steel_density'])/volume,.002)
        self.assertTrue(all(v>0 for v in inertia))
        self.assertLess(center,self.a['spear_length']/2)
        for index,expected in enumerate([self.a['spear_length'],self.a['width'],self.a['thickness']]):
            self.assertAlmostEqual(max(v[index] for v in vertices)-min(v[index] for v in vertices),expected)
        tip=[v for v in vertices if v[0]==self.a['spear_length']]
        self.assertAlmostEqual(max(v[1] for v in tip)-min(v[1] for v in tip),self.a['width'])
        self.assertAlmostEqual(max(v[2] for v in tip)-min(v[2] for v in tip),self.a['tip_thickness'])

    def test_uniform_ellipse_known_mass_and_inertia(self):
        a=copy.deepcopy(self.a);a['tip_thickness']=a['thickness']
        m,x,I=mass_properties(a)
        ry,rz,L=a['width']/2,a['thickness']/2,a['spear_length']
        self.assertAlmostEqual(m,math.pi*ry*rz*L*a['steel_density'])
        self.assertAlmostEqual(x,L/2)
        for actual,expected in zip(I,[m*(ry*ry+rz*rz)/4,m*(L*L/12+rz*rz/4),m*(L*L/12+ry*ry/4)]):
            self.assertAlmostEqual(actual,expected)

    def test_invalid_tip_rejected(self):
        for key,value in [('width',0),('tip_length',1.1),('tip_thickness',.05),('thickness',float('nan'))]:
            cfg=copy.deepcopy(self.cfg);cfg['attachment'][key]=value
            with self.subTest(key=key),self.assertRaises(ValueError):validate_config(cfg)
