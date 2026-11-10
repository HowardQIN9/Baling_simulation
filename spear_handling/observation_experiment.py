#!/usr/bin/env python3
"""Empty patrol -> RGB-D bale estimates -> persistent IDs -> revisit evaluation.

Only vehicle truth is supplied to perception. Bale truth is held by a separate
post-run evaluator. This is a fixed-route perception baseline, not SLAM.
"""
import argparse
from collections import deque
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
import uuid
import cv2
import numpy as np
from generate import ROOT
from four_bale_scene import generate_scene,material_config,DEFAULT_LAYOUT
from sensor_rig import install_rig,add_image_panels
sys.path.insert(0,str(ROOT))
from bale_autonomy.perception import detect,to_world,wrap_axis
from bale_autonomy.object_memory import BaleMemory
from bale_autonomy.planning import integrate,REAR_AXLE_OFFSET,rectangle,polygon_gap
from bale_autonomy.transport import decode_image,stamp


SURVEY_CAMERAS=('front','roof_left','roof_right')


def patrol_path(start):
    """Three fixed empty observation corridors, independent of bale detections."""
    path=[[*start,1]]; phases=['left_outbound']; curvature=[0.]
    pose=tuple(start)
    for name,length,k in [('left_outbound',32.,0.),('turn_top',math.pi*6.5,-1/6.5),
                          ('middle_return',27.,0.),('turn_bottom',math.pi*6.5,1/6.5),('right_revisit',27.,0.)]:
        count=math.ceil(length/.15)
        for _ in range(count):
            pose=integrate(pose,length/count,k)
            path.append([*pose,1]);phases.append(name);curvature.append(k)
    return np.array(path),phases,np.array(curvature)


def interpolate_pose(history,t):
    """Interpolate synchronized vehicle poses; never read a bale pose."""
    if not history or t<history[0][0] or t>history[-1][0]: return None
    for i in range(len(history)-1,0,-1):
        ta,a=history[i-1];tb,b=history[i]
        if ta<=t<=tb:
            if tb-ta>.15:return None
            f=(t-ta)/max(tb-ta,1e-12)
            qa,qb=np.array(a[3:]),np.array(b[3:]);qa/=np.linalg.norm(qa);qb/=np.linalg.norm(qb)
            dot=float(qa@qb)
            if dot<0:qb=-qb;dot=-dot
            if dot>.9995:q=(1-f)*qa+f*qb;q/=np.linalg.norm(q)
            else:
                theta=math.acos(max(-1.,min(1.,dot)))
                q=(math.sin((1-f)*theta)*qa+math.sin(f*theta)*qb)/math.sin(theta)
            return [*((1-f)*np.array(a[:3])+f*np.array(b[:3])),*q]
    return list(history[-1][1]) if t==history[-1][0] else None


class Streams:
    def __init__(self,node,cameras):
        from gz.msgs10.image_pb2 import Image
        from gz.msgs10.pose_v_pb2 import Pose_V
        self.lock=threading.Lock();self.vehicles=deque(maxlen=200);self.received=0.
        self.images={n:{k:deque(maxlen=8) for k in ['rgb','depth']} for n in SURVEY_CAMERAS};self.callbacks=[]
        def vehicle(msg):
            p=next((p for p in msg.pose if p.name=='simple_tractor'),None)
            if p is None:return
            pose=[p.position.x,p.position.y,p.position.z,p.orientation.w,p.orientation.x,p.orientation.y,p.orientation.z]
            with self.lock:self.vehicles.append((stamp(msg),pose));self.received=time.monotonic()
        self.callbacks.append(vehicle);node.subscribe(Pose_V,'/spear/world_poses',vehicle)
        for name in SURVEY_CAMERAS:
            for kind in ['rgb','depth']:
                def receive(msg,n=name,k=kind):
                    with self.lock:self.images[n][k].append((stamp(msg),msg))
                self.callbacks.append(receive);node.subscribe(Image,cameras[name]['topic']+'/'+kind,receive)

    def snapshot(self):
        with self.lock:return list(self.vehicles),self.received,{n:{k:list(v) for k,v in d.items()} for n,d in self.images.items()}


class EvaluationTruth:
    """Quarantined truth storage: queried only after the patrol has stopped."""
    def __init__(self,node):
        from gz.msgs10.pose_v_pb2 import Pose_V
        self.initial={};self.final={};self.lock=threading.Lock()
        def receive(msg):
            values={p.name:[p.position.x,p.position.y,p.position.z,p.orientation.w,p.orientation.x,p.orientation.y,p.orientation.z]
                    for p in msg.pose if p.name.startswith('bale_')}
            with self.lock:
                if not self.initial and stamp(msg)>2:self.initial=values
                self.final=values
        self.callback=receive;node.subscribe(Pose_V,'/spear/world_poses',receive)

    def evaluate(self,tracks):
        from scipy.optimize import linear_sum_assignment
        with self.lock:truth=dict(self.final);initial=dict(self.initial)
        confirmed=[t for t in tracks if t['confirmed']];names=sorted(truth)
        rows=[]
        if names and confirmed:
            costs=np.array([[math.dist(t['position_world'][:2],truth[n][:2]) for n in names] for t in confirmed])
            rr,cc=linear_sum_assignment(costs)
            for i,j in zip(rr,cc):
                track=confirmed[i];pose=truth[names[j]];w,x,y,z=pose[3:]
                truth_yaw=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))+math.pi/2
                rows.append(dict(id=track['id'],truth_name=names[j],estimated_xy=track['position_world'][:2],truth_xy=pose[:2],
                    error_m=float(costs[i,j]),long_axis_yaw_error_deg=math.degrees(abs(wrap_axis(track['yaw_world']-truth_yaw))),
                    reobservations=track['reobservations'],observations=track['observations'],passes=track['passes']))
        movement=max((math.dist(p[:2],initial[n][:2]) for n,p in truth.items() if n in initial),default=0.)
        passed=len(names)==4 and len(confirmed)==4 and len(rows)==4 and all(r['error_m']<.30 and r['long_axis_yaw_error_deg']<10 and r['reobservations']>=1 for r in rows) and movement<.02
        return dict(passed=passed,truth_count=len(names),confirmed_count=len(confirmed),matches=rows,
            max_bale_motion_m=movement,max_error_m=max((r['error_m'] for r in rows),default=None),
            position_rmse_m=math.sqrt(np.mean([r['error_m']**2 for r in rows])) if rows else None,
            acceptance='4 confirmed unique objects, each revisited after >5 s on another pass; XY <0.30 m, long-axis yaw <10 deg; bales unmoved')


def yaw_of(p):
    w,x,y,z=p[3:];return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))


def publish_image(pub,rgb,t):
    from gz.msgs10.image_pb2 import Image,RGB_INT8
    msg=Image(width=rgb.shape[1],height=rgb.shape[0],step=rgb.shape[1]*3,pixel_format_type=RGB_INT8,data=rgb.tobytes())
    msg.header.stamp.sec=int(t);msg.header.stamp.nsec=int((t-int(t))*1e9);pub.publish(msg)


def map_image(tracks,vehicle,trail,path,now):
    image=np.full((720,720,3),245,np.uint8)
    def pixel(xy):return tuple(np.rint([360+xy[0]*11,360-xy[1]*11]).astype(int))
    for k in range(-25,26,5):
        cv2.line(image,pixel([k,-28]),pixel([k,28]),(225,225,225),1)
        cv2.line(image,pixel([-28,k]),pixel([28,k]),(225,225,225),1)
    cv2.polylines(image,[np.array([pixel(p[:2]) for p in path])],False,(205,205,205),1)
    if len(trail)>1:cv2.polylines(image,[np.array([pixel(p) for p in trail])],False,(120,120,120),2)
    for track in tracks:
        xy=track['position_world'][:2];pt=pixel(xy)
        color=(30,160,40) if track['visibility']=='visible' else (200,100,30)
        if not track['confirmed']:color=(150,150,150)
        cv2.circle(image,pt,8,color,2)
        d=np.array([math.cos(track['yaw_world']),math.sin(track['yaw_world'])])*1.2
        cv2.line(image,pixel(np.array(xy)-d),pixel(np.array(xy)+d),color,3)
        cv2.putText(image,track['id']+' '+('seen' if track['visibility']=='visible' else 'memory'),(pt[0]+10,pt[1]-5),cv2.FONT_HERSHEY_SIMPLEX,.45,color,1)
    p=pixel(vehicle[:2]);yaw=yaw_of(vehicle)
    cv2.arrowedLine(image,p,pixel(np.array(vehicle[:2])+2*np.array([math.cos(yaw),math.sin(yaw)])),(40,40,200),3)
    count=sum(t['confirmed'] for t in tracks)
    cv2.putText(image,f'RGB-D object memory | confirmed: {count} | t={now:.1f}s',(15,25),cv2.FONT_HERSHEY_SIMPLEX,.55,(30,30,30),1)
    cv2.putText(image,'Vehicle pose: simulator baseline. Bale positions: RGB-D estimates.',(15,700),cv2.FONT_HERSHEY_SIMPLEX,.45,(30,30,30),1)
    return image


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--headless',action='store_true')
    parser.add_argument('--close-on-finish',action='store_true')
    parser.add_argument('--speed',type=float,default=.8)
    parser.add_argument('--start-delay',type=float,default=5.)
    args=parser.parse_args()
    if not .1<=args.speed<=1. or not 0<=args.start_delay<=60:parser.error('speed must be 0.1..1.0; start-delay 0..60')
    cfg=material_config();layout=json.loads(DEFAULT_LAYOUT.read_text())
    run=ROOT/'runs'/('observation_'+time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:6]);run.mkdir(parents=True)
    generate_scene(cfg,layout,run/'world.sdf',sensors=True);cameras=install_rig(run/'world.sdf',run/'cameras.json')
    path,passes,bends=patrol_path(layout['tractor'])
    (run/'patrol.json').write_text(json.dumps(dict(path=path.tolist(),passes=passes,source='fixed survey lanes; not a bale-target planner'),indent=2))
    (run/'settings.json').write_text(json.dumps(dict(vars(args),vehicle_pose_source='simulator truth',bale_pose_source='RGB-D only',mapping_cameras=list(SURVEY_CAMERAS)),indent=2))
    os.environ['GZ_PARTITION']='observation_'+uuid.uuid4().hex
    from gz.transport13 import Node
    from gz.msgs10.image_pb2 import Image
    from gz.msgs10.twist_pb2 import Twist
    from gz.msgs10.double_pb2 import Double
    node=Node();streams=Streams(node,cameras);evaluator=EvaluationTruth(node);memory=BaleMemory()
    drive=node.advertise('/model/simple_tractor/cmd_vel',Twist)
    valves=[node.advertise('/tractor/loader/'+n+'/valve',Double) for n in ['lift','tilt']]
    pubs={n:node.advertise('/tractor/observation/'+n+'/rgb',Image) for n in [*SURVEY_CAMERAS,'map']}
    panels={n:dict(topic='/tractor/observation/'+n,title=n+' detections') for n in SURVEY_CAMERAS}
    panels['map']=dict(topic='/tractor/observation/map',title='Remembered bales: RGB-D estimates')
    gui=(ROOT/'worlds/autonomy_gui.config').read_text().replace('6 -14 15 0 0.78 1.57','0 0 65 0 1.57079632679 1.57079632679')
    (run/'gui.config').write_text(add_image_panels(gui,panels))
    report=dict(passed=False,route_completed=False,run=str(run));server=None
    log_obs=(run/'observations.jsonl').open('w');log_vehicle=(run/'vehicle_trajectory.jsonl').open('w');log_map=(run/'map_history.jsonl').open('w')
    last_camera={n:-100. for n in SURVEY_CAMERAS};last_keyframe=dict(last_camera)
    last_pose=None;last_print=-10.;last_map=-1.;last_any_image=time.monotonic();trail=[];velocity=0.;index=0;now=0.;event_count=0
    rear_path=path[:,:2]-REAR_AXLE_OFFSET*np.column_stack((np.cos(path[:,2]),np.sin(path[:,2])))
    lengths=np.r_[0,np.cumsum(np.linalg.norm(np.diff(rear_path,axis=0),axis=1))]
    deadline=time.monotonic()+1200
    print('RUN: '+str(run),flush=True)
    try:
        with (run/'server.log').open('w') as log:
            cmd=['gz','sim','-v','3','-r','--physics-engine','gz-physics-dartsim-plugin',str(run/'world.sdf')]
            cmd[2:2]=['-s','--headless-rendering'] if args.headless else ['--gui-config',str(run/'gui.config')]
            server=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        startup=time.monotonic()+90
        while True:
            history,received,images=streams.snapshot()
            if server.poll() is not None or time.monotonic()>startup:raise RuntimeError('Startup failed')
            if history and drive.has_connections() and all(images[n]['rgb'] and images[n]['depth'] for n in SURVEY_CAMERAS):break
            time.sleep(.05)
        while True:
            history,received,images=streams.snapshot()
            if server.poll() is not None:raise RuntimeError('Gazebo exited during observation')
            if time.monotonic()>deadline:raise RuntimeError('Experiment wall-time limit')
            if time.monotonic()-received>2:raise RuntimeError('Vehicle telemetry stale')
            now,vehicle=history[-1]
            if last_pose is not None and now==last_pose[0]:time.sleep(.005);continue
            dt=.05 if last_pose is None else min(.2,now-last_pose[0]);last_pose=(now,vehicle)
            yaw=yaw_of(vehicle);rear=np.array(vehicle[:2])-REAR_AXLE_OFFSET*np.array([math.cos(yaw),math.sin(yaw)])
            stop=min(len(path),index+100)
            index+=int(np.argmin(np.linalg.norm(rear_path[index:stop]-rear,axis=1)))
            phase=passes[index]
            for name in SURVEY_CAMERAS:
                rgbq,depthq=images[name]['rgb'],images[name]['depth']
                candidates=[x for x in rgbq if x[0]<=now and x[0]-last_camera[name]>=.38]
                if not candidates or not depthq:continue
                t,rgbmsg=candidates[-1];td,depthmsg=min(depthq,key=lambda p:abs(p[0]-t))
                pose=interpolate_pose(history,t)
                if pose is None or abs(td-t)>.005 or now-t>.6:continue
                last_camera[name]=t;last_any_image=time.monotonic()
                rgb=decode_image(rgbmsg,'rgb');depth=decode_image(depthmsg,'depth')
                camera=dict(cameras[name],pose=cameras[name]['pose_model'])
                odom=dict(position=pose[:3],quaternion_xyzw=[*pose[4:],pose[3]])
                detections=[to_world(d,odom) for d in detect(rgb,depth,camera,attitude=odom['quaternion_xyzw'],minimum_forward=2.)]
                ids=memory.update(detections,t,name,phase)
                log_obs.write(json.dumps(dict(time=t,camera=name,pass_name=phase,vehicle_pose=pose,depth_offset_s=td-t,detections=detections,ids=ids))+'\n')
                annotated=cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR)
                for i,d in enumerate(detections):
                    x,y,w,h=d['bbox'];key=ids.get(i,'?')
                    cv2.rectangle(annotated,(x,y),(x+w,y+h),(20,220,20),2)
                    cv2.putText(annotated,key+f" ({d['position_world'][0]:.1f},{d['position_world'][1]:.1f})",(max(x,0),max(y-6,15)),cv2.FONT_HERSHEY_SIMPLEX,.45,(20,220,20),1)
                publish_image(pubs[name],cv2.cvtColor(annotated,cv2.COLOR_BGR2RGB),t)
                if t-last_keyframe[name]>10. or len(memory.events)>event_count:
                    folder=run/'keyframes';folder.mkdir(exist_ok=True);base=folder/f'{t:08.2f}_{name}'
                    cv2.imwrite(str(base)+'_rgb.png',cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR));cv2.imwrite(str(base)+'_detections.png',annotated)
                    np.savez_compressed(str(base)+'_depth.npz',depth=depth)
                    last_keyframe[name]=t
                event_count=len(memory.events)
            if time.monotonic()-last_any_image>8:raise RuntimeError('No fresh synchronized camera pairs')
            if now-last_map>.5:
                trail.append(vehicle[:2]);snapshot=memory.snapshot(now)
                view=map_image(snapshot,vehicle,trail,path,now)
                publish_image(pubs['map'],cv2.cvtColor(view,cv2.COLOR_BGR2RGB),now)
                cv2.imwrite(str(run/'map_latest.png'),view)
                log_map.write(json.dumps(dict(time=now,pass_name=phase,tracks=snapshot))+'\n');last_map=now
            remaining=lengths[-1]-lengths[index]
            finished=index>=len(path)-5 and math.dist(vehicle[:2],path[-1,:2])<.4
            if finished:
                report['route_completed']=True
                break
            target=min(len(path)-1,int(np.searchsorted(lengths,lengths[index]+1.6)))
            delta=rear_path[target]-rear
            lateral=-math.sin(yaw)*delta[0]+math.cos(yaw)*delta[1]
            curvature=float(np.clip(2*lateral/max(delta@delta,.16),-.19,.19))
            upcoming=bends[index:min(index+20,len(bends))]
            cruise=min(args.speed,.45) if np.max(np.abs(upcoming))>.09 or abs(curvature)>.10 else args.speed
            requested=min(cruise,math.sqrt(max(0,2*.20*remaining)),max(.08,.6*remaining)) if now>=args.start_delay else 0.
            velocity+=float(np.clip(requested-velocity,-.25*dt,.20*dt))
            twist=Twist();twist.linear.x=velocity;twist.angular.z=velocity*curvature;drive.publish(twist)
            for pub in valves:pub.publish(Double(data=0.))
            log_vehicle.write(json.dumps(dict(time=now,pose=vehicle,pass_name=phase,path_index=index,command_speed=velocity,command_yaw_rate=velocity*curvature))+'\n')
            if now-last_print>5:
                print(f'{now:6.1f}s {phase:15s} speed={velocity:.2f} confirmed={sum(t["confirmed"] for t in memory.tracks.values())} revisited={sum(t["reobservations"]>0 for t in memory.tracks.values())}',flush=True);last_print=now
        drive.publish(Twist())
        report['evaluation']=evaluator.evaluate(memory.snapshot(now))
        report['perception_checks_passed']=report['evaluation']['passed']
        report['passed']=report['route_completed'] and report['evaluation']['passed']
    except KeyboardInterrupt:report['error']='user interrupted'
    except Exception as exc:report['error']=str(exc);print('ERROR: '+str(exc),flush=True)
    finally:
        drive.publish(Twist())
        for pub in valves:pub.publish(Double(data=0.))
        (run/'memory.json').write_text(json.dumps(dict(time=now,tracks=memory.snapshot(now),events=memory.events),indent=2)+'\n')
        for file in [log_obs,log_vehicle,log_map]:file.close()
        (run/'report.json').write_text(json.dumps(report,indent=2)+'\n')
        print('RESULT: '+str(report['passed'])+' | '+str(run/'report.json'),flush=True)
        if server is not None and server.poll() is None:
            from gz.msgs10.world_control_pb2 import WorldControl
            from gz.msgs10.boolean_pb2 import Boolean
            node.request('/world/tractor_world/control',WorldControl(pause=True),WorldControl,Boolean,500)
            if not args.headless and not args.close_on_finish:
                print('Scene retained. Close Gazebo or Ctrl+C to finish.',flush=True)
                try:
                    while server.poll() is None:time.sleep(.2)
                except KeyboardInterrupt:pass
            if server.poll() is None:
                os.killpg(server.pid,signal.SIGINT)
                try:server.wait(timeout=8)
                except subprocess.TimeoutExpired:os.killpg(server.pid,signal.SIGKILL);server.wait()
        report['server_returncode']=server.returncode if server else None
        report['task_checks_passed']=report['passed'];report['passed']=report['passed'] and report['server_returncode']==0
        (run/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    return 0 if report['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
