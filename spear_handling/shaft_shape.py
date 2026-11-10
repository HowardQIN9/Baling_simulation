"""Elliptical shaft mesh and mass properties, X along shaft, wide axis Y.

The last tip_length metres taper only in Z. A 2 mm tip thickness is an
explicit mesh approximation, not a measured edge dimension. Material forces
are still supplied separately by EmbeddedSpear; this mesh is not a straw solver.
"""
import math
from pathlib import Path
import xml.etree.ElementTree as ET


def radii(attachment):
    if attachment.get('shape', 'cylinder') == 'ellipse':
        return attachment['width']/2, attachment['thickness']/2
    return attachment['diameter']/2, attachment['diameter']/2


def rings(a):
    length = a['spear_length']
    return [(0., a['thickness']/2),
            (length-a['tip_length'], a['thickness']/2),
            (length, a['tip_thickness']/2)]


def mass_properties(a):
    """Exact Simpson integration of cubic slice moments of the ideal ellipse."""
    ry = a['width']/2
    volume = first = second = y2 = z2 = 0.
    points = rings(a)
    for (x0, b0), (x1, b1) in zip(points, points[1:]):
        for x, b, weight in [(x0,b0,1), ((x0+x1)/2,(b0+b1)/2,4), (x1,b1,1)]:
            dv = (x1-x0)/6*weight*math.pi*ry*b
            volume += dv
            first += x*dv
            second += x*x*dv
            y2 += ry*ry/4*dv
            z2 += b*b/4*dv
    center = first/volume
    rho = a['steel_density']
    xx = second-volume*center*center
    return rho*volume, center, [rho*(y2+z2), rho*(xx+z2), rho*(xx+y2)]


def mesh_data(a, segments=64):
    """Closed, outward-facing triangle mesh; total length includes the taper."""
    ry = a['width']/2
    vertices = [(x, ry*math.cos(2*math.pi*j/segments), rz*math.sin(2*math.pi*j/segments))
                for x, rz in rings(a) for j in range(segments)]
    faces = []
    for k in range(2):
        for j in range(segments):
            n = (j+1)%segments
            u,v,w,t = k*segments+j,k*segments+n,(k+1)*segments+n,(k+1)*segments+j
            faces += [(u,v,w),(u,w,t)]
    vertices += [(0.,0.,0.), (a['spear_length'],0.,0.)]
    for j in range(segments):
        n = (j+1)%segments
        faces += [(3*segments,n,j), (3*segments+1,2*segments+j,2*segments+n)]
    return vertices, faces


def write_mesh(a, output):
    vertices, faces = mesh_data(a)
    # DART requires explicit normals matching mesh vertices.
    normals = [[0.,0.,0.] for _ in vertices]
    for face in faces:
        p,q,r = (vertices[i] for i in face)
        u = [q[i]-p[i] for i in range(3)]
        v = [r[i]-p[i] for i in range(3)]
        n = [u[1]*v[2]-u[2]*v[1], u[2]*v[0]-u[0]*v[2], u[0]*v[1]-u[1]*v[0]]
        for index in face:
            for axis in range(3): normals[index][axis] += n[axis]
    normals = [[v/math.sqrt(sum(t*t for t in n)) for v in n] for n in normals]
    def add(parent, tag, text=None, **attrs):
        node = ET.SubElement(parent, tag, attrs)
        if text is not None: node.text = str(text)
        return node
    root = ET.Element('COLLADA', xmlns='http://www.collada.org/2005/11/COLLADASchema', version='1.4.1')
    asset=add(root,'asset');add(asset,'unit',name='meter',meter='1');add(asset,'up_axis','Z_UP')
    geom=add(add(root,'library_geometries'),'geometry',id='shaft',name='shaft')
    mesh=add(geom,'mesh');source=add(mesh,'source',id='positions')
    add(source,'float_array',' '.join(f'{v:.12g}' for point in vertices for v in point),id='positions-array',count=str(3*len(vertices)))
    accessor=add(add(source,'technique_common'),'accessor',source='#positions-array',count=str(len(vertices)),stride='3')
    for name in ('X','Y','Z'):add(accessor,'param',name=name,type='float')
    source=add(mesh,'source',id='normals')
    add(source,'float_array',' '.join(f'{v:.12g}' for normal in normals for v in normal),id='normals-array',count=str(3*len(normals)))
    accessor=add(add(source,'technique_common'),'accessor',source='#normals-array',count=str(len(normals)),stride='3')
    for name in ('X','Y','Z'):add(accessor,'param',name=name,type='float')
    add(add(mesh,'vertices',id='vertices'),'input',semantic='POSITION',source='#positions')
    triangles=add(mesh,'triangles',count=str(len(faces)))
    add(triangles,'input',semantic='VERTEX',source='#vertices',offset='0')
    add(triangles,'input',semantic='NORMAL',source='#normals',offset='1')
    add(triangles,'p',' '.join(f'{i} {i}' for face in faces for i in face))
    scene=add(add(root,'library_visual_scenes'),'visual_scene',id='Scene')
    add(add(scene,'node',id='shaft-node'),'instance_geometry',url='#shaft')
    add(add(root,'scene'),'instance_visual_scene',url='#Scene')
    ET.indent(root)
    ET.ElementTree(root).write(Path(output),encoding='unicode',xml_declaration=True)
