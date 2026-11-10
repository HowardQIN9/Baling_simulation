#!/usr/bin/env python3
"""Coordinate-guided four-bale physical pickup, stacking and delivery mission."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid
import numpy as np
from scipy.spatial.transform import Rotation
from generate import ROOT
from four_bale_scene import generate_scene, material_config, DEFAULT_LAYOUT
from two_bale_cycle import Cycle, stack_ok, stack_metrics
from insertion_experiment import StableWindow, clip, approach_speed
from recovery import RecoveryAgent
sys.path.insert(0,str(ROOT))
from bale_autonomy.planning import plan, Follower, rectangle, polygon_gap, wrap, connector, REAR_AXLE_OFFSET
from mission_routes import demo_route, local_alignment
from mission_map import MissionMap
from sensor_rig import add_image_panels


def local_pose(p):
    """Fixed north-facing handling frame: local X = world Y."""
    q=Rotation.from_euler('z',-math.pi/2)*Rotation.from_quat([*p[4:],p[3]])
    x,y,z,w=q.as_quat()
    return [p[1],-p[0],p[2],w,x,y,z]


class PairTelemetry:
    def __init__(self,raw,mission):self.raw,self.mission=raw,mission
    def state(self,name,msg):self.raw.state(name,msg)
    def snapshot(self):
        states,poses,stamp,received=self.raw.snapshot()
        original_states=dict(states)
        self.mission.world_poses=poses
        transformed={n:local_pose(p) for n,p in poses.items()}
        for alias,name in zip(['bale_1','bale_2'],self.mission.pair):
            if name in poses:transformed[alias]=local_pose(poses[name])
            if 'material_'+name in states:states['material_'+alias]=original_states['material_'+name]
        return states,transformed,stamp,received


def footprint_clear(pose,obstacles,payload_offset=None):
    # Separate chassis and front assembly: the wide chassis is behind the load.
    shapes=[rectangle(*pose,2.3,-2.3,1.55),rectangle(*pose,4.25,2.0,1.02)]
    if payload_offset is not None:
        forward,lateral=payload_offset
        c,s=math.cos(pose[2]),math.sin(pose[2])
        x=pose[0]+c*forward-s*lateral;y=pose[1]+s*forward+c*lateral
        shapes.append(rectangle(x,y,pose[2],.64,-.64,1.24))
    return all(np.all(np.abs(shape)<29.5) and all(polygon_gap(shape,b)>.025 for b in obstacles) for shape in shapes)


def coordinate_route(start,goal,valid):
    return demo_route(start,goal,valid)


def final_scene_metrics(cfg,layout,poses):
    """Recheck BOTH delivered pairs from one final world snapshot."""
    rows=[];footprints=[]
    for pair,slot in zip(layout['planned_pairs'],layout['target_area']['slots']):
        upper,lower=[poses[n] for n in pair]
        metrics=stack_metrics(cfg,upper,lower)
        error=math.dist(lower[:2],slot)
        rows.append(dict(pair=pair,drop_error_m=error,stack=metrics,
            passed=bool(stack_ok(metrics) and metrics['horizontal_offset_m']<=.10
                        and abs(metrics['lower_bottom_m'])<.03 and error<.15)))
        shapes=[]
        for p in [upper,lower]:
            w,x,y,z=p[3:];yaw=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
            shapes.append(rectangle(*p[:2],yaw,cfg['bale']['width']/2,-cfg['bale']['width']/2,cfg['bale']['length']/2))
        footprints.append(shapes)
    gap=min(polygon_gap(a,b) for a in footprints[0] for b in footprints[1])
    return dict(passed=bool(all(r['passed'] for r in rows) and gap>0),pairs=rows,
                minimum_pair_footprint_gap_m=gap,
                acceptance='Both pairs: stack offset <=0.10 m, drop XY error <0.15 m, ground contact, no inter-pair overlap')


class Mission(Cycle):
    stack_offset_limit = .10
    def __init__(self,cfg,run,args,layout):
        self.pair=layout['planned_pairs'][0];self.layout=layout;self.world_poses={};self.curvature=0.;self.navigation=False
        super().__init__(cfg,run,args)
        from gz.msgs10.double_v_pb2 import Double_V
        raw=self.telemetry
        for name in ['bale_3','bale_4']:
            cb=lambda msg,n=name:raw.state('material_'+n,msg)
            self.callbacks.append(cb);self.node.subscribe(Double_V,'/spear/material/'+name,cb)
        self.telemetry=PairTelemetry(raw,self)
        self.deadline=time.monotonic()+3600
        self.report.update(guidance='Baler-style known coordinates; simulator vehicle pose and close-range handling feedback; no SLAM',deliveries=[])
        self.world_trace=(run/'world_trajectory.jsonl').open('w')
        self.live_map=MissionMap(self.node,run,layout)

    def command(self,requested=0.,lift=0.,tilt=0.,immediate=False):
        self.commanded=0. if immediate else self.commanded+clip(requested-self.commanded,.12*self.dt)
        msg=self.Twist();msg.linear.x=self.commanded;msg.angular.z=self.commanded*self.curvature
        self.drive.publish(msg)
        for n,v in [('lift',lift),('tilt',tilt)]:self.pubs[n].publish(self.Double(data=v))
        self.last_commands=[self.commanded,lift,tilt,msg.angular.z]

    def refresh(self):
        super().refresh()
        self.world_trace.write(json.dumps(dict(time=self.now,phase=self.phase,pair=self.pair,poses=self.world_poses))+'\n')
        self.live_map.update(self.now,self.world_poses,self.phase)

    def vehicle(self):
        p=self.world_poses['simple_tractor'];w,x,y,z=p[3:]
        return (p[0],p[1],math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))

    def navigate(self,name,goal,carrying=False,alignment_attempt=0):
        self.curvature=0.;self.stop_and_wait(name+'_initial_stop')
        vehicle=self.vehicle();payload=None
        if carrying:
            p=self.world_poses[self.pair[1]];c,s=math.cos(vehicle[2]),math.sin(vehicle[2]);dx,dy=p[0]-vehicle[0],p[1]-vehicle[1]
            payload=(c*dx+s*dy,-s*dx+c*dy)
        obstacles=[]
        for item in self.layout['bales']:
            n=item['name']
            if carrying and n in self.pair:continue
            p=self.world_poses[n];w,x,y,z=p[3:];yaw=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
            obstacles.append(rectangle(*p[:2],yaw,.6096,-.6096,1.2192))
        valid=lambda p:footprint_clear(p,obstacles,payload)
        print('PLAN: '+name+' '+str(vehicle)+' -> '+str(goal),flush=True)
        path,info=local_alignment(vehicle,goal,valid) if alignment_attempt else coordinate_route(vehicle,goal,valid)
        (self.run/(name+'_path.json')).write_text(json.dumps(dict(path=path,planner=info,goal=goal),indent=2))
        self.live_map.path=path
        follower=Follower(path,final_position_tolerance=.018,heading_tolerance=.003,lookahead=1.0)
        entry=dict(name=name,start_time=self.now,goal=goal,planner=info);self.report['stages'].append(entry);self.phase=name
        previous=self.vehicle();previous_time=self.now;speed=0.
        while True:
            self.refresh();pose=self.vehicle()
            if max(abs(pose[0]),abs(pose[1]))>28 or abs(self.world_poses["simple_tractor"][2])>.3:
                raise RuntimeError("Vehicle left safe field envelope")
            dt=self.now-previous_time
            if dt>0:speed=((pose[0]-previous[0])*math.cos(pose[2])+(pose[1]-previous[1])*math.sin(pose[2]))/dt
            previous,previous_time=pose,self.now
            if carrying:self.require_carried(True)
            v,w,done=follower.command(pose,speed)
            # Position is a hard stop boundary, independent of heading tolerance.
            terminal=follower.section==len(follower.sections)-1
            remaining=goal[1]-pose[1]
            if terminal and remaining<.12:break
            if done:break
            if self.now-entry['start_time']>350:raise RuntimeError('Navigation timeout: '+name)
            # Retain conservative loaded speed; faster empty straight travel.
            distance=math.dist(pose[:2],goal[:2])
            if not carrying and distance>4 and abs(w/max(abs(v),.01))<.08:v*=1.7;w*=1.7
            self.curvature=w/v if abs(v)>.001 else 0.
            # Track a virtual continuation of the final line, not a point that
            # collapses onto the axle and loses heading control near the stop.
            if terminal and 0<remaining<2.8 and abs(wrap(pose[2]-goal[2]))<.25:
                rear_x=pose[0]-REAR_AXLE_OFFSET*math.cos(pose[2])
                dx=goal[0]-rear_x
                lateral=-math.sin(pose[2])*dx+math.cos(pose[2])
                self.curvature=float(np.clip(2*lateral/(dx*dx+1.),-.19,.19))
            end=follower.path[follower.sections[follower.section][1]]
            stopping_distance=math.dist(pose[:2],end[:2])
            brake_cap=math.sqrt(2*.08*max(0.,stopping_distance-.10))
            v=math.copysign(min(abs(v),brake_cap,.35 if v<0 else .8),v)
            self.command(v)
        self.curvature=0.;self.stop_and_wait(name+'_stop')
        final=self.vehicle()
        if abs(final[0]-goal[0])>.025 or abs(wrap(final[2]-goal[2]))>.006:
            if alignment_attempt>=2:raise RuntimeError('Stopped at goal but alignment needs operator: '+name)
            entry.update(completed=False,alignment_retry=True,end_time=self.now,final_pose=final)
            return self.navigate(name+'_realign',goal,carrying,alignment_attempt+1)
        entry.update(completed=True,end_time=self.now,final_pose=final)
        self.save()

    def insert(self,name):
        """Scene-2 recovery: detect following, brake, partial retreat, press, retry."""
        origin=self.poses[self.selected][0]
        target=self.args.pair_depth if self.selected=='bale_2' else .60
        agent=RecoveryAgent(step=1000.,cap=3000.,attempts=3,retreat_fraction=.5)
        record=dict(pair=list(self.pair),selected=self.selected,stage=name,events=agent.events)
        self.report.setdefault('insertion_recovery',[]).append(record)
        def guard():
            if self.poses[self.selected][0]-origin>.6:raise RuntimeError('Insertion displacement exceeded recovery budget (0.6 m)')
            if self.selected=='bale_2':self.check_stack()
            if agent.failure:raise RuntimeError(agent.failure)
        def control():
            g=self.geometry();down=-self.states['material_'+self.selected][5]
            scale,press=agent.tick(self.now,self.poses['simple_tractor'][0],self.poses[self.selected][0],
                g['depth_m'],1,abs(self.speed),self.commanded,down,self.tip()[2],g['min_overlap_m'],
                self.attitude(self.selected)['bottom_height_m']<.04,self.states['lift'][0],self.states['tilt'][0])
            if agent.failure:raise RuntimeError(agent.failure)
            lift,tilt=agent.valves(press)
            requested=-.05 if scale<0 else scale*approach_speed(target-g['depth_m'],.1 if agent.attempts else .2)
            return requested,lift,tilt
        try:
            self.stage(name,control=control,done=lambda:self.geometry()['depth_m']>=target-.01 and agent.state=='drive',timeout=180.,guard=guard)
            self.stop_and_wait(name+'_stop')
        finally:
            record.update(attempts=agent.attempts,failure=agent.failure,final_depth_m=self.geometry()['depth_m'],bale_displacement_m=self.poses[self.selected][0]-origin)
            self.save()

    def align_empty(self):
        stable=StableWindow(1.);height=self.cfg['bale']['height']*.5
        self.stage('align_empty',control=lambda:self.align(height),done=lambda:stable.update(self.now,abs(self.tip()[2]-height)<.006 and abs(self.angle())<.008),timeout=60.)

    def execute(self):
        self.stage('startup_wait',dwell=self.args.start_delay)
        for index,pair in enumerate(self.layout['planned_pairs']):
            self.pair=pair;self.selected='bale_1';self.previous_stamp=None;self.refresh()
            self.align_empty()
            # Known baler coordinates select the approach; local feedback handles contact.
            target=next(b for b in self.layout['bales'] if b['name']==pair[0])['position']
            tip_offset=self.tip()[0]-self.poses['simple_tractor'][0]
            goal=(target[0],target[1]-self.cfg['bale']['width']/2-tip_offset-.4,math.pi/2)
            self.navigate(f'pair{index+1}_approach_first',goal)
            if self.args.check_stage=='approach':
                self.report.update(outcome='approach_verified',passed=True);return
            self.insert('insert_first')
            self.raise_payload('lift_first_above_second',self.cfg['bale']['height']+.18)
            self.translate_payload('approach_second',self.poses['bale_2'][0])
            self.lower_and_align_stack();self.place('place_on_second',self.cfg['bale']['height'])
            self.check_stack_precision();self.withdraw('withdraw_upper');self.check_stack_precision()
            self.selected='bale_2';self.align_empty();self.insert('insert_lower')
            self.raise_payload('lift_pair',.25,pair=True)
            slot=self.layout['target_area']['slots'][index]
            vehicle=self.vehicle();p=self.world_poses[pair[1]]
            c,s=math.cos(vehicle[2]),math.sin(vehicle[2]);dx,dy=p[0]-vehicle[0],p[1]-vehicle[1]
            forward,lateral=c*dx+s*dy,-s*dx+c*dy
            goal=(slot[0]+lateral,slot[1]-forward,math.pi/2)
            self.navigate(f'pair{index+1}_deliver',goal,True)
            if self.args.check_stage=='loaded-turn':
                self.report.update(outcome='loaded_turn_verified',passed=True);return
            # Final straight correction compensates stop distance and loader drift.
            self.translate_payload('fine_align_drop',slot[1],pair=True)
            self.place('place_pair_on_ground',0.,pair=True);self.withdraw('withdraw_pair')
            error=math.dist(self.world_poses[pair[1]][:2],slot)
            metrics=self.stack()
            if error>.15 or not stack_ok(metrics) or abs(metrics['lower_bottom_m'])>.03:raise RuntimeError('Delivery outside tolerance')
            self.report['deliveries'].append(dict(pair=pair,slot=slot,error_m=error,stack=metrics))
            self.save()
        self.report['final_verification']=final_scene_metrics(self.cfg,self.layout,self.world_poses)
        if not self.report['final_verification']['passed']:raise RuntimeError('Final four-bale placement check failed')
        self.report.update(outcome='four_bale_mission_completed',passed=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--headless',action='store_true');parser.add_argument('--close-on-finish',action='store_true')
    parser.add_argument('--start-delay',type=float,default=5.)
    parser.add_argument('--check-stage',choices=['approach','loaded-turn'],help='Stop after a short validation segment')
    args=parser.parse_args();args.pair_depth=.8;args.stop_after='complete'
    cfg=material_config();layout=json.loads(DEFAULT_LAYOUT.read_text())
    run=ROOT/'runs'/('four_bale_mission_'+time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:6]);run.mkdir(parents=True)
    generate_scene(cfg,layout,run/'world.sdf',sensors=not args.headless)
    (run/'config.json').write_text(json.dumps(cfg,indent=2));(run/'layout.json').write_text(json.dumps(layout,indent=2))
    os.environ['GZ_PARTITION']='mission_'+uuid.uuid4().hex
    cycle=Mission(cfg,run,args,layout);server=None
    print('RUN: '+str(run),flush=True)
    try:
        cmd=['gz','sim','-v','3','-r','--physics-engine','gz-physics-dartsim-plugin',str(run/'world.sdf')]
        if args.headless:cmd.insert(2,'-s')
        else:
            gui=(ROOT/'worlds/autonomy_gui.config').read_text().replace('6 -14 15 0 0.78 1.57','0 0 65 0 1.57079632679 1.57079632679')
            gui=add_image_panels(gui,{'mission_map':dict(topic='/tractor/mission/map',title='Task map and planned path')}).replace('>345</property>','>540</property>').replace('>285</property>','>560</property>')
            (run/'gui.config').write_text(gui);cmd[2:2]=['--gui-config',str(run/'gui.config')]
        with (run/'server.log').open('w') as log:server=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        cycle.server=server;deadline=time.monotonic()+60
        while True:
            states,poses,stamp,received=cycle.telemetry.snapshot()
            if all('material_bale_'+str(i) in states for i in range(1,5)) and 'lift' in states and 'tilt' in states and 'contact' in states and all(p.has_connections() for p in [cycle.drive,*cycle.pubs.values()]):break
            if server.poll() is not None or time.monotonic()>deadline:raise RuntimeError('Startup failed')
            time.sleep(.1)
        cycle.refresh();cycle.execute()
    except KeyboardInterrupt:cycle.report.update(outcome='user_stopped',passed=False,failed_phase=cycle.phase)
    except Exception as exc:
        cycle.report.update(outcome='failed',passed=False,failed_phase=cycle.phase,error=str(exc));print('ERROR: '+str(exc),flush=True)
    finally:
        cycle.command(immediate=True);cycle.trace.close();cycle.world_trace.close();cycle.save()
        print('RESULT: '+cycle.report['outcome']+' | '+str(run/'report.json'),flush=True)
        if server is not None and server.poll() is None:
            from gz.msgs10.world_control_pb2 import WorldControl
            from gz.msgs10.boolean_pb2 import Boolean
            cycle.node.request('/world/tractor_world/control',WorldControl(pause=True),WorldControl,Boolean,500)
            if not args.headless and not args.close_on_finish:
                print('Scene retained. Close Gazebo or Ctrl+C to finish.',flush=True)
                try:
                    while server.poll() is None:time.sleep(.2)
                except KeyboardInterrupt:pass
            if server.poll() is None:
                os.killpg(server.pid,signal.SIGINT)
                try:server.wait(timeout=8)
                except subprocess.TimeoutExpired:os.killpg(server.pid,signal.SIGKILL);server.wait()
        cycle.report['server_returncode']=server.returncode if server else None
        cycle.report['task_checks_passed']=cycle.report['passed']
        cycle.report['passed']=cycle.report['passed'] and cycle.report['server_returncode']==0
        cycle.save()
    return 0 if cycle.report['passed'] else 1

if __name__=='__main__':raise SystemExit(main())
