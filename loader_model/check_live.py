"""Isolated sensor-free DART check of measured pins and moving cylinder visuals."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import threading
import time
import uuid
import xml.etree.ElementTree as ET
import numpy as np
from .geometry import ROOT,transform,DATA


def main():
    out=Path(tempfile.mkdtemp(prefix='loader_calibration_',dir=ROOT/'runs'))
    os.environ['GZ_PARTITION']='loader_geometry_'+uuid.uuid4().hex
    os.environ['GZ_SIM_SYSTEM_PLUGIN_PATH']=str(ROOT/'build')
    from gz.transport13 import Node
    from gz.msgs10.double_pb2 import Double
    from gz.msgs10.double_v_pb2 import Double_V
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.math7 import Quaterniond
    tree=ET.parse(ROOT/'worlds/simple_tractor.sdf');world=tree.getroot().find('world')
    for plugin in list(world.findall('plugin')):
        if 'Sensors' in plugin.get('name',''):world.remove(plugin)
    for link in world.findall('model/link'):
        for sensor in list(link.findall('sensor')):link.remove(sensor)
    tree.write(out/'world.sdf',encoding='unicode')
    model=world.find("model[@name='simple_tractor']")
    cfg=model.find("plugin[@name='bale_sim::LoaderCylinderVisuals']")
    section=float(cfg.findtext('rod_section_length'));count=int(cfg.findtext('rod_section_count'))
    def matrix(p):
        q=p.orientation
        quat=Quaterniond(q.w,q.x,q.y,q.z)
        rpy=quat.euler()
        return transform([p.position.x,p.position.y,p.position.z,rpy.x(),rpy.y(),rpy.z()])
    node=Node();lock=threading.Lock();states={};snapshot=None;errors=[];samples=0
    diagnostics=[]
    max_errors={'barrel_pin_m':0.,'rod_pin_m':0.,'axis_rad':0.,'pivot_m':0.}
    lengths={name:[] for name in ('lift','tilt')}
    def receive_pose(msg):
        nonlocal snapshot,samples
        poses={p.name:matrix(p) for p in msg.pose}
        needed=['chassis','loader_mount','loader_boom','attachment_carrier']
        if not all(n in poses for n in needed):return
        try:
            for c in cfg.findall('cylinder'):
                kind=c.get('name');barrel_length=float(c.findtext('barrel_length'))
                for side in (-1,1):
                    prefix=f'loader_cylinder_{kind}_{side}'
                    if prefix+'_barrel' not in poses:return
                    a=np.array([*map(float,c.findtext('base_pin').split()),1.]);a[1]=side*float(c.findtext('half_spacing'))
                    b=np.array([*map(float,c.findtext('rod_pin').split()),1.]);b[1]=a[1]
                    base=poses[c.findtext('base_link')];tip=poses[c.findtext('rod_link')]
                    start=base@a;end=tip@b;distance=float(np.linalg.norm(end[:3]-start[:3]))
                    lengths[kind].append(distance)
                    barrel=base@poses[prefix+'_barrel']
                    barrel_start=barrel@np.array([0,0,-barrel_length/2,1.])
                    max_errors['barrel_pin_m']=max(max_errors['barrel_pin_m'],float(np.linalg.norm(start[:3]-barrel_start[:3])))
                    direction=(end[:3]-start[:3])/distance
                    angle=math.acos(float(np.clip(barrel[:3,2]@direction,-1,1)))
                    max_errors['axis_rad']=max(max_errors['axis_rad'],angle)
                    rod_tips=[(base@poses[prefix+'_rod_'+str(i)]@np.array([0,0,section/2,1.]))[:3] for i in range(count)]
                    max_errors['rod_pin_m']=max(max_errors['rod_pin_m'],min(float(np.linalg.norm(p-end[:3])) for p in rod_tips))
            reference=poses['chassis']@transform(json.loads(DATA.read_text())['reference']['pose_in_chassis'])
            expected=reference@np.array([1.9202,0,1.9202,1.])
            max_errors['pivot_m']=max(max_errors['pivot_m'],float(np.linalg.norm(poses['loader_boom'][:3,3]-expected[:3])))
        except Exception as e:
            errors.append(str(e));return
        with lock:snapshot=msg.header.stamp.sec+msg.header.stamp.nsec*1e-9;samples+=1
    callbacks=[]
    for name in ('lift','tilt'):
        def receive(m,n=name):
            with lock:states[n]=list(m.data)
        callbacks.append(receive);node.subscribe(Double_V,'/tractor/loader/'+name+'/state',receive)
    node.subscribe(Pose_V,'/world/tractor_world/pose/info',receive_pose)
    def geometry(m):diagnostics.append(list(m.data))
    node.subscribe(Double_V,'/tractor/loader/geometry/state',geometry)
    pubs={}
    log=(out/'server.log').open('w')
    server=subprocess.Popen(['gz','sim','-s','-r','--physics-engine','gz-physics-dartsim-plugin',str(out/'world.sdf')],stdout=log,stderr=log,start_new_session=True)
    report={'run':str(out),'partition':os.environ['GZ_PARTITION'],'passed':False,'phases':{}}
    def phase(name,duration,lift=0.,tilt=0.):
        with lock:start=snapshot
        deadline=time.monotonic()+40
        while True:
            for n,value in [('lift',lift),('tilt',tilt)]:pubs[n].publish(Double(data=value))
            with lock:now=snapshot
            if now is not None and now-start>=duration:break
            if server.poll() is not None or time.monotonic()>deadline:raise RuntimeError('Timed out in '+name)
            time.sleep(.025)
        with lock:report['phases'][name]={n:list(v) for n,v in states.items()}
    try:
        deadline=time.monotonic()+60
        while True:
            with lock:ready=snapshot is not None and all(n in states for n in ('lift','tilt'))
            if ready:break
            if time.monotonic()>deadline or server.poll() is not None:raise RuntimeError('Missing geometry/actuator telemetry; see server.log')
            time.sleep(.05)
        # Advertise controls after the server is known to be up. Cold publisher
        # discovery before gz starts is intermittently lost on this host.
        pubs={n:node.advertise('/tractor/loader/'+n+'/valve',Double) for n in ('lift','tilt')}
        deadline=time.monotonic()+15
        while not all(p.has_connections() for p in pubs.values()):
            if time.monotonic()>deadline:raise RuntimeError('Valve topic connection unavailable')
            time.sleep(.05)
        phase('lowered',1.)
        phase('raise',3.,lift=.5)
        phase('hold',1.)
        phase('tilt_independent',2.,tilt=.4)
        phase('hold_tilt',1.)
        phase('dump',2.,tilt=-.4)
        phase('lower',2.,lift=-.5)
        phase('final_hold',1.)
        p=report['phases']
        report['checks']={
          'lift_moved':p['raise']['lift'][0]-p['lowered']['lift'][0]>.08,
          'tilt_independent':p['tilt_independent']['tilt'][0]-p['hold']['tilt'][0]>.05 and abs(p['tilt_independent']['lift'][0]-p['hold']['lift'][0])<.02,
          'lowered_again':p['lower']['lift'][0]<p['raise']['lift'][0]-.05,
          'barrels_fixed_to_base_pins':max_errors['barrel_pin_m']<.003,
          'rods_follow_end_pins':max_errors['rod_pin_m']<.003,
          'cylinder_axis_alignment':max_errors['axis_rad']<.003,
          'boom_pivot_at_A':max_errors['pivot_m']<.001,
          'visuals_not_below_barrel_length':bool(diagnostics) and all(row[i]==0 for row in diagnostics for i in (3,6,9,12)),
          'no_callback_errors':not errors}
        report['passed']=all(report['checks'].values())
    except Exception as e:report['error']=str(e)
    finally:
        for pub in pubs.values():pub.publish(Double(data=0.))
        if server.poll() is None:
            os.killpg(server.pid,signal.SIGINT)
            try:server.wait(timeout=8)
            except subprocess.TimeoutExpired:os.killpg(server.pid,signal.SIGKILL);server.wait()
        log.close()
        report.update(server_exit=server.returncode,pose_packets=samples,max_errors=max_errors,
                      cylinder_length_ranges_m={k:[min(v),max(v)] for k,v in lengths.items() if v},callback_errors=errors[:5])
        (out/'report.json').write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report,indent=2),flush=True)
    raise SystemExit(0 if report['passed'] else 1)


if __name__=='__main__':main()
