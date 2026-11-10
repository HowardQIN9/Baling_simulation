"""Candidate RGB-D placements, calibrated in Gazebo +X-forward camera coordinates."""
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
import numpy as np
from generate import ROOT
sys.path.insert(0,str(ROOT))
from loader_model.geometry import resolve_frames, transform, pose_values

CANDIDATES = {
    'front': dict(parent='chassis', pose_model=[2.05,0,2.25,0,.20,0], hfov_deg=60, role='existing baseline'),
    'roof_left': dict(parent='chassis', pose_model=[0.,.8,3.25,0,.28,.30], hfov_deg=100, role='fixed wide-area left/front view'),
    'roof_right': dict(parent='chassis', pose_model=[0.,-.8,3.25,0,.28,-.30], hfov_deg=100, role='fixed wide-area right/front view'),
    'fork': dict(parent='attachment_carrier', pose_parent=[.10,-1.15,.80,0,.50,.15], hfov_deg=90, role='moving close-range manipulation view'),
}


def install_rig(world_path, metadata_path=None):
    tree=ET.parse(world_path); model=tree.getroot().find("world/model[@name='simple_tractor']")
    frames=resolve_frames(model)
    # Replace only camera sensors in this generated world, not model geometry.
    for link in model.findall('link'):
        for sensor in list(link.findall('sensor')):
            if sensor.get('type') in ('camera','depth_camera','rgbd_camera'): link.remove(sensor)
    metadata={}
    for name,spec in CANDIDATES.items():
        parent=spec['parent']; parent_frame=frames[parent]
        local=transform(spec['pose_parent']) if 'pose_parent' in spec else np.linalg.inv(parent_frame)@transform(spec['pose_model'])
        pose=pose_values(local); hfov=math.radians(spec['hfov_deg']); width,height=640,480
        fx=width/(2*math.tan(hfov/2))
        metadata[name]=dict(spec,pose_parent=pose,parent_at_zero=parent_frame.tolist(),width=width,height=height,
            fx=fx,fy=fx,cx=width/2,cy=height/2,hfov=hfov,near=.10,far=30.,rate_hz=5.,
            topic='/tractor/sensor_audit/'+name,depth_convention='axial +X metres',
            camera_axes='+X forward, +Y left, +Z up',rgb_depth_pose_shared=True)
        link=model.find(f"link[@name='{parent}']")
        for kind,typ in [('rgb','camera'),('depth','depth_camera')]:
            sensor=ET.SubElement(link,'sensor',name='audit_'+name+'_'+kind,type=typ)
            for tag,value in [('pose',' '.join(map(str,pose))),('always_on','true'),('update_rate','5'),('topic',metadata[name]['topic']+'/'+kind)]:
                ET.SubElement(sensor,tag).text=value
            cam=ET.SubElement(sensor,'camera'); ET.SubElement(cam,'horizontal_fov').text=str(hfov)
            image=ET.SubElement(cam,'image')
            for tag,value in [('width',width),('height',height),('format','R8G8B8')]: ET.SubElement(image,tag).text=str(value)
            clip=ET.SubElement(cam,'clip'); ET.SubElement(clip,'near').text='.10'; ET.SubElement(clip,'far').text='30'
    ET.indent(tree); tree.write(world_path,encoding='unicode')
    if metadata_path: Path(metadata_path).write_text(json.dumps(metadata,indent=2)+'\n')
    return metadata


def pose_matrix(pose):
    from geometry import rotate
    result=np.eye(4)
    result[:3,:3]=np.array([rotate(pose[3:],axis) for axis in np.eye(3)]).T
    result[:3,3]=pose[:3]
    return result


def camera_world_matrix(camera,poses):
    parent = (pose_matrix(poses['attachment_carrier']) if camera['parent']=='attachment_carrier'
              else pose_matrix(poses['simple_tractor'])@np.array(camera['parent_at_zero']))
    return parent@transform(camera['pose_parent'])


def visible_bale_pixels(depth,camera,poses,cfg):
    """Truth-labelled depth surface pixels for an audit; NOT a bale detector/map."""
    v,u=np.indices(depth.shape)
    valid=np.isfinite(depth)&(depth>camera['near'])&(depth<camera['far'])
    d=depth[valid]
    local=np.column_stack((d,-(u[valid]-camera['cx'])*d/camera['fx'],-(v[valid]-camera['cy'])*d/camera['fy']))
    matrix=camera_world_matrix(camera,poses)
    world=local@matrix[:3,:3].T+matrix[:3,3]
    half=np.array([cfg['bale']['width'],cfg['bale']['length'],cfg['bale']['height']])/2
    output={}
    for name,pose in poses.items():
        if not name.startswith('bale_'): continue
        bale=pose_matrix(pose)
        points=(world-bale[:3,3])@bale[:3,:3]
        inside=np.all(np.abs(points)<=half+.025,axis=1)
        count=int(inside.sum())
        pixels=np.column_stack((u[valid][inside],v[valid][inside]))
        output[name]=dict(surface_pixels=count,bbox_xyxy=[*pixels.min(axis=0).tolist(),*pixels.max(axis=0).tolist()] if count else None)
    return output


def add_image_panels(gui_text,cameras):
    """Gazebo GUI ImageDisplay panels; each selector also offers depth topics."""
    for index,(name,cam) in enumerate(cameras.items()):
        x=560+(index%2)*350; y=15+(index//2)*295
        title=cam.get('title',name+' RGB-D')
        gui_text+=f'''\n<plugin filename="ImageDisplay" name="Camera {name}">
  <gz-gui><title>{title}</title>
    <property type="string" key="state">floating</property>
    <property type="bool" key="showTitleBar">true</property>
    <property type="double" key="width">345</property>
    <property type="double" key="height">285</property>
    <property type="double" key="x">{x}</property>
    <property type="double" key="y">{y}</property>
  </gz-gui><topic>{cam['topic']}/rgb</topic><topic_picker>true</topic_picker>
</plugin>\n'''
    return gui_text
