"""Rigid frame calculations and reproducible application of field geometry."""
import copy
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
DATA=Path(__file__).with_name('field_measurements.json')


def transform(values):
    x,y,z,r,p,w=map(float,values)
    cr,sr,cp,sp,cw,sw=math.cos(r),math.sin(r),math.cos(p),math.sin(p),math.cos(w),math.sin(w)
    result=np.eye(4)
    result[:3,:3]=np.array([[cw,-sw,0],[sw,cw,0],[0,0,1]]) @ np.array([[cp,0,sp],[0,1,0],[-sp,0,cp]]) @ np.array([[1,0,0],[0,cr,-sr],[0,sr,cr]])
    result[:3,3]=[x,y,z]
    return result


def pose_values(t):
    # Generated geometry is planar, but this also resolves arbitrary rigid frames.
    pitch=math.asin(float(np.clip(-t[2,0],-1,1)))
    return [*t[:3,3],math.atan2(t[2,1],t[2,2]),pitch,math.atan2(t[1,0],t[0,0])]


def text(values):return ' '.join(f'{float(v):.12g}' for v in values)


def resolve_frames(model):
    nodes={n.get('name'):n for n in model if n.tag in ('frame','link')}
    known={'__model__':np.eye(4)}
    visiting=set()
    def resolve(name):
        if name in known:return known[name]
        if name in visiting:raise ValueError('Cyclic SDF frame reference: '+name)
        visiting.add(name)
        node=nodes[name];pose=node.find('pose')
        parent=pose.get('relative_to') if pose is not None else None
        parent=parent or (node.get('attached_to','__model__') if node.tag=='frame' else '__model__')
        known[name]=resolve(parent) @ transform((pose.text if pose is not None else '0 0 0 0 0 0').split())
        visiting.remove(name)
        return known[name]
    for name in nodes:resolve(name)
    return known


def el(parent,tag,value=None,**attrs):
    n=ET.SubElement(parent,tag,attrs)
    if value is not None:n.text=str(value)
    return n


def set_pose(node,values,relative=None):
    p=node.find('pose')
    if p is None:p=el(node,'pose')
    p.attrib.clear()
    if relative:p.set('relative_to',relative)
    p.text=text(values)


def box(link,name,a,b,width,height,visual,collision=True):
    a,b=np.array(a),np.array(b);delta=b-a;length=float(np.linalg.norm(delta))
    pitch=-math.atan2(delta[2],math.hypot(delta[0],delta[1]));yaw=math.atan2(delta[1],delta[0])
    values=[*((a+b)/2),0,pitch,yaw]
    for kind in (['collision'] if collision else [])+(['visual'] if visual else []):
        n=el(link,kind,name=name+'_'+kind);set_pose(n,values)
        el(el(el(n,'geometry'),'box'),'size',text([length,width,height]))
        if kind=='visual':
            m=el(n,'material');el(m,'ambient','0.70 0.06 0.06 1');el(m,'diffuse','0.70 0.06 0.06 1')
        else:
            o=el(el(el(n,'surface'),'friction'),'ode');el(o,'mu',.6);el(o,'mu2',.6)


def inertia_from_boxes(link,total):
    # Retain legacy assembly mass; distribution follows the approximate boxes.
    parts=[]
    for c in link.findall('collision'):
        dims=np.array(list(map(float,c.findtext('geometry/box/size').split())))
        t=transform(c.findtext('pose','0 0 0 0 0 0').split())
        parts.append((float(np.prod(dims)),dims,t))
    volume=sum(v for v,_,_ in parts)
    center=sum((v*t[:3,3] for v,_,t in parts),np.zeros(3))/volume
    tensor=np.zeros((3,3))
    for volume_i,size,t in parts:
        m=total*volume_i/volume
        diagonal=m*np.array([size[1]**2+size[2]**2,size[0]**2+size[2]**2,size[0]**2+size[1]**2])/12
        d=t[:3,3]-center
        tensor+=t[:3,:3] @ np.diag(diagonal) @ t[:3,:3].T+m*((d@d)*np.eye(3)-np.outer(d,d))
    old=link.find('inertial')
    if old is not None:link.remove(old)
    i=el(link,'inertial');el(i,'mass',total);set_pose(i,[*center,0,0,0]);n=el(i,'inertia')
    for r,c,key in [(0,0,'ixx'),(1,1,'iyy'),(2,2,'izz'),(0,1,'ixy'),(0,2,'ixz'),(1,2,'iyz')]:el(n,key,f'{tensor[r,c]:.12g}')


def calibration_report(data=None):
    data=data or json.loads(DATA.read_text())
    pts=data['measured_points_xz_m']
    result={}
    for kind,a,b in [('lift','C','D'),('tilt','E','F')]:
        length=math.dist(pts[a],pts[b]);direct=data['direct_pin_lengths_m'][kind]
        result[kind]=dict(coordinate_length_m=length,direct_length_m=direct,coordinate_minus_direct_m=length-direct,
                          barrel_length_m=data['measured_barrel_lengths_m'][kind])
    return result


def apply_calibration(model,data=None):
    data=data or json.loads(DATA.read_text())
    # Remove only our generated frames/plugin, then regenerate deterministically.
    for n in list(model):
        if (n.tag=='frame' and (n.get('name')=='vehicle_reference' or n.get('name','').startswith('loader_pin_'))) or n.get('name')=='bale_sim::LoaderCylinderVisuals':model.remove(n)
    reference=el(model,'frame',name='vehicle_reference',attached_to='chassis')
    set_pose(reference,data['reference']['pose_in_chassis'],'chassis')
    frames=resolve_frames(model)
    ref=frames['vehicle_reference']
    points={k:ref @ np.array([x,0,z,1.]) for k,(x,z) in data['measured_points_xz_m'].items()}
    approx=data['approximation'];y=approx['arm_half_spacing_m']
    A=points['A'][:3];hinge=np.array(approx['carrier_hinge_in_model'])
    pitch=math.atan2(A[2]-hinge[2],hinge[0]-A[0])
    boom=model.find("link[@name='loader_boom']");mount=model.find("link[@name='loader_mount']")
    set_pose(boom,[*data['measured_points_xz_m']['A'][:1],0,data['measured_points_xz_m']['A'][1],0,pitch,0],'vehicle_reference')
    set_pose(mount,[A[0],0,(.95+A[2])/2,0,0,0],'__model__')
    boom_t=ref @ transform([data['measured_points_xz_m']['A'][0],0,data['measured_points_xz_m']['A'][1],0,pitch,0])
    mount_t=transform(list(map(float,mount.findtext('pose').split())))
    for link in (boom,mount):
        for n in list(link):
            if n.tag in ('visual','collision'):link.remove(n)
    for side in (-1,1):
        a=A.copy();a[1]=side*y
        bend=points['E'][:3].copy();bend[1]=side*y
        end=hinge.copy();end[1]=side*y
        inv=np.linalg.inv(boom_t)
        local=lambda p:(inv @ np.append(p,1.))[:3]
        for index,(u,v) in enumerate([(a,bend),(bend,end)]):
            box(boom,f'arm_{side}_{index}',local(u),local(v),*approx['arm_cross_section_m'],True)
        d=points['D'][:3].copy();d[1]=side*y
        ab=bend-a
        projection=a+ab*float(np.clip((d-a)@ab/(ab@ab),0,1))
        box(boom,f'rod_pin_lug_{side}',local(projection),local(d),.08,.08,True)
        # Keep the lower mounting leg at the legacy collision-checked station;
        # an approximate upper bracket reaches the measured pivot, without
        # moving A/C/D/E/F to hide tire interference.
        leg_x=approx['mount_leg_x_in_model_m']
        lower=np.array([leg_x,side*y,.95]);upper=np.array([leg_x,side*y,A[2]])
        mi=np.linalg.inv(mount_t)
        box(mount,f'mast_{side}',(mi@np.append(lower,1))[:3],(mi@np.append(upper,1))[:3],.16,.18,True)
        pivot_side=A.copy();pivot_side[1]=side*y
        box(mount,f'pivot_bracket_{side}',(mi@np.append(upper,1))[:3],(mi@np.append(pivot_side,1))[:3],.16,.14,True)
        c=points['C'][:3].copy();c[1]=side*y
        support=c.copy();support[0]=leg_x
        box(mount,f'cylinder_base_bracket_{side}',(mi@np.append(support,1))[:3],(mi@np.append(c,1))[:3],.10,.10,True)
    cross_a=hinge.copy();cross_b=hinge.copy();cross_a[1]=-y;cross_b[1]=y
    box(boom,'crossmember',(np.linalg.inv(boom_t)@np.append(cross_a,1))[:3],(np.linalg.inv(boom_t)@np.append(cross_b,1))[:3],.16,.16,True)
    inertia_from_boxes(boom,300.);inertia_from_boxes(mount,140.)
    # Tilt hinge and attachment geometry remain independent and unchanged.
    frames=resolve_frames(model)
    owners={'A':'loader_mount','C':'loader_mount','D':'loader_boom','E':'loader_boom','F':'attachment_carrier'}
    locals_={}
    for key,owner in owners.items():
        p=points[key].copy();local=np.linalg.inv(frames[owner])@p;locals_[key]=local[:3]
        frame=el(model,'frame',name='loader_pin_'+key,attached_to=owner)
        set_pose(frame,[*local[:3],0,0,0],owner)
        # Mid-plane frames encode measured X/Z only; lateral twin pin placement
        # remains a retained 0.7 m half-spacing assumption.
    plugin=el(model,'plugin',name='bale_sim::LoaderCylinderVisuals',filename='libLoaderCylinderVisuals.so')
    el(plugin,'rod_section_length',approx['rod_section_length_m']);el(plugin,'rod_section_count',approx['rod_section_count'])
    for kind,start,end in [('lift','C','D'),('tilt','E','F')]:
        c=el(plugin,'cylinder',name=kind)
        for tag,value in [('base_link',owners[start]),('rod_link',owners[end]),('base_pin',text(locals_[start])),('rod_pin',text(locals_[end])),('barrel_length',data['measured_barrel_lengths_m'][kind]),('barrel_radius',approx['barrel_visual_radii_m'][kind]),('rod_radius',approx['rod_visual_radius_m']),('half_spacing',y)]:el(c,tag,value)
    return dict(pivot_model_m=A.tolist(),initial_boom_pitch_rad=pitch,carrier_hinge_model_m=hinge.tolist(),
                pin_lengths=calibration_report(data),field_coordinates_adjusted=False)
