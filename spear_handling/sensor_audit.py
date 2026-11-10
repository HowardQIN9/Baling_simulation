#!/usr/bin/env python3
"""Capture real rendered RGB/depth at field-start or during the existing two-bale cycle."""
import argparse
from collections import deque
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
import uuid
import xml.etree.ElementTree as ET
import numpy as np
import cv2
from generate import ROOT,generate
from four_bale_scene import material_config,generate_scene,DEFAULT_LAYOUT
from two_bale_cycle import Cycle
from validate import Telemetry
from sensor_rig import install_rig,camera_world_matrix,visible_bale_pixels,add_image_panels
sys.path.insert(0,str(ROOT))
from bale_autonomy.transport import decode_image,stamp

PHASES=['align_first','lift_first_above_second_hold','fine_align_stack','withdraw_upper_verify','lift_pair_hold','withdraw_pair_verify']


class Recorder:
    def __init__(self,cameras,cfg,run,node):
        from gz.msgs10.image_pb2 import Image
        self.cameras,self.cfg,self.run=cameras,cfg,run
        self.lock=threading.Lock();self.buffers={n:{k:deque(maxlen=8) for k in ['rgb','depth']} for n in cameras}
        self.history=deque(maxlen=100);self.callbacks=[];self.saved={};self.current_phase=None;self.phase_start=0.
        for name,cam in cameras.items():
            for kind in ['rgb','depth']:
                def receive(msg,n=name,k=kind):
                    with self.lock: self.buffers[n][k].append((stamp(msg),msg))
                self.callbacks.append(receive);node.subscribe(Image,cam['topic']+'/'+kind,receive)

    def tick(self,now,poses,phase):
        self.history.append((now,poses))
        if phase!=self.current_phase:
            self.current_phase=phase;self.phase_start=now
        if phase not in PHASES+['field_start'] or now-self.phase_start<.6: return
        if phase=='align_first' and now<6.: return
        for name,cam in self.cameras.items():
            key=phase+'/'+name
            if key in self.saved: continue
            with self.lock:
                rgb=list(self.buffers[name]['rgb']);depth=list(self.buffers[name]['depth'])
            if not rgb or not depth: continue
            t,m=rgb[-1];td,dm=min(depth,key=lambda x:abs(x[0]-t))
            tp,p=min(self.history,key=lambda x:abs(x[0]-t))
            if t<self.phase_start+.4 or abs(td-t)>.005 or abs(tp-t)>.051 or now-t>.5: continue
            color=decode_image(m,'rgb');depth_image=decode_image(dm,'depth')
            out=self.run/'captures'/phase;out.mkdir(parents=True,exist_ok=True)
            cv2.imwrite(str(out/(name+'_rgb.png')),cv2.cvtColor(color,cv2.COLOR_RGB2BGR))
            np.save(out/(name+'_depth.npy'),depth_image)
            finite=np.isfinite(depth_image)&(depth_image>cam['near'])&(depth_image<cam['far'])
            preview=np.zeros(depth_image.shape,dtype=np.uint8)
            preview[finite]=(255*(1-np.clip(depth_image[finite]/20,0,1))).astype(np.uint8)
            cv2.imwrite(str(out/(name+'_depth.png')),cv2.applyColorMap(preview,cv2.COLORMAP_TURBO))
            measurement=dict(camera=name,phase=phase,rgb_time_s=t,depth_offset_s=td-t,pose_offset_s=tp-t,
                camera_world=camera_world_matrix(cam,p).tolist(),poses=p,finite_depth_fraction=float(finite.mean()),
                bales=visible_bale_pixels(depth_image,cam,p,self.cfg),
                evaluation='truth-labelled rendered surface pixels; not perception estimates')
            self.saved[key]=measurement
            (out/(name+'.json')).write_text(json.dumps(measurement,indent=2)+'\n')
            print('CAPTURE '+key+' '+str({n:v['surface_pixels'] for n,v in measurement['bales'].items()}),flush=True)

    def finish(self):
        (self.run/'observations.json').write_text(json.dumps(self.saved,indent=2)+'\n')
        phases=list(dict.fromkeys(v['phase'] for v in self.saved.values()))
        for phase in phases:
            panels=[]
            for name in self.cameras:
                path=self.run/'captures'/phase/(name+'_rgb.png')
                rgb=cv2.imread(str(path)) if path.is_file() else np.zeros((480,640,3),np.uint8)
                label=name+' | '+phase
                rgb=cv2.copyMakeBorder(rgb,35,0,0,0,cv2.BORDER_CONSTANT,value=(35,35,35))
                cv2.putText(rgb,label,(12,24),cv2.FONT_HERSHEY_SIMPLEX,.6,(255,255,255),1)
                panels.append(rgb)
            cv2.imwrite(str(self.run/(phase+'_views.jpg')),np.vstack((np.hstack(panels[:2]),np.hstack(panels[2:]))))


class AuditCycle(Cycle):
    def refresh(self):
        super().refresh()
        self.recorder.tick(self.now,self.poses,self.phase)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene',choices=['field','handling'],default='field')
    parser.add_argument('--gui',action='store_true',help='Show scene and live camera panels; closes after capture')
    args=parser.parse_args()
    cfg=material_config()
    run=ROOT/'runs'/('sensor_audit_'+time.strftime('%Y%m%d_%H%M%S')+'_'+args.scene+'_'+uuid.uuid4().hex[:6]);run.mkdir(parents=True)
    if args.scene=='field': generate_scene(cfg,json.loads(DEFAULT_LAYOUT.read_text()),run/'world.sdf',sensors=True)
    else: generate(cfg,run/'world.sdf',sensors=True)
    cameras=install_rig(run/'world.sdf',run/'cameras.json')
    (run/'config.json').write_text(json.dumps(cfg,indent=2)+'\n')
    (run/'source_sha256.json').write_text(json.dumps({str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [Path(__file__).resolve(),ROOT/'spear_handling/sensor_rig.py',ROOT/'spear_handling/two_bale_cycle.py',ROOT/'spear_handling/generate.py']},indent=2))
    os.environ['GZ_PARTITION']='sensor_audit_'+uuid.uuid4().hex
    from gz.transport13 import Node
    from gz.msgs10.pose_v_pb2 import Pose_V
    cycle=None
    if args.scene=='handling':
        controls=argparse.Namespace(start_delay=8.,pair_depth=.8,drop_x=12.,stop_after='complete')
        cycle=AuditCycle(cfg,run,controls);node=cycle.node;telemetry=cycle.telemetry
    else:
        node=Node();telemetry=Telemetry();node.subscribe(Pose_V,'/spear/world_poses',telemetry.pose)
    recorder=Recorder(cameras,cfg,run,node)
    if cycle: cycle.recorder=recorder
    server=None;report=dict(scene=args.scene,gui=args.gui,passed=False,run=str(run))
    print('RUN: '+str(run),flush=True)
    try:
        with (run/'server.log').open('w') as log:
            cmd=['gz','sim','-v','3','-r','--physics-engine','gz-physics-dartsim-plugin',str(run/'world.sdf')]
            if args.gui:
                gui=(ROOT/'worlds/autonomy_gui.config').read_text()
                if args.scene=='field': gui=gui.replace('6 -14 15 0 0.78 1.57','4 0 55 0 1.57079632679 1.57079632679')
                (run/'gui.config').write_text(add_image_panels(gui,cameras))
                cmd[2:2]=['--gui-config',str(run/'gui.config')]
            else: cmd[2:2]=['-s','--headless-rendering']
            server=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        deadline=time.monotonic()+90
        if cycle: cycle.server=server
        while True:
            states,poses,t,received=telemetry.snapshot()
            if server.poll() is not None: raise RuntimeError('Gazebo exited; inspect server.log')
            if time.monotonic()>deadline: raise RuntimeError('Startup telemetry timed out')
            ready=t is not None and 'attachment_carrier' in poses and 'bale_2' in poses and time.monotonic()-received<2
            if cycle: ready=ready and all(n in states for n in ['lift','tilt','contact','material_bale_1','material_bale_2']) and all(p.has_connections() for p in [cycle.drive,*cycle.pubs.values()])
            if ready: break
            time.sleep(.05)
        if cycle:
            cycle.refresh();cycle.execute();report['handling_outcome']=cycle.report['outcome']
        else:
            deadline=time.monotonic()+90
            while len(recorder.saved)<len(cameras):
                _,poses,t,received=telemetry.snapshot()
                if server.poll() is not None or time.monotonic()>deadline: raise RuntimeError('Camera capture timed out; inspect server.log')
                if t is not None and time.monotonic()-received<2: recorder.tick(t,poses,'field_start')
                time.sleep(.03)
        expected=(PHASES if cycle else ['field_start'])
        missing=[p+'/'+c for p in expected for c in cameras if p+'/'+c not in recorder.saved]
        report.update(missing_captures=missing,captured=len(recorder.saved),passed=not missing and (cycle is None or cycle.report['passed']))
    except Exception as exc:
        report['error']=str(exc);print('ERROR '+str(exc),flush=True)
    except KeyboardInterrupt: report['error']='interrupted'
    finally:
        if cycle:
            cycle.command(immediate=True);cycle.trace.close();cycle.save()
        if server is not None and server.poll() is None:
            from gz.msgs10.world_control_pb2 import WorldControl
            from gz.msgs10.boolean_pb2 import Boolean
            try:
                node.request('/world/tractor_world/control',WorldControl(pause=True),WorldControl,Boolean,500)
            except Exception as exc:
                report['pause_error']=str(exc)
            time.sleep(.2)
            os.killpg(server.pid,signal.SIGINT)
            try:server.wait(timeout=8)
            except subprocess.TimeoutExpired:os.killpg(server.pid,signal.SIGKILL);server.wait()
        recorder.finish();report['server_returncode']=server.returncode if server else None
        report['capture_and_task_checks_passed']=report['passed']
        report['shutdown_clean']=report['server_returncode']==0
        report['passed']=report['passed'] and report['shutdown_clean']
        (run/'audit_report.json').write_text(json.dumps(report,indent=2)+'\n')
        print('RESULT '+str(report['passed'])+' | '+str(run/'audit_report.json'),flush=True)
    return 0 if report['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
