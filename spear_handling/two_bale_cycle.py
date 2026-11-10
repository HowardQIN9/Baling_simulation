#!/usr/bin/env python3
"""Truth-guided, straight-route two-bale stack and transport experiment."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid
import xml.etree.ElementTree as ET

from generate import ROOT, generate
from geometry import engagement, bale_attitude, transform, rotate, inverse_point
from insertion_experiment import clip, boom_jacobian, approach_speed, StableWindow
from validate import Telemetry, tilt_tracking_command


def stack_metrics(cfg, upper, lower):
    relative = inverse_point(lower, upper[:3])
    return dict(horizontal_offset_m=math.hypot(relative[0], relative[1]),
                world_horizontal_offset_m=math.hypot(upper[0]-lower[0], upper[1]-lower[1]),
                center_height_error_m=relative[2]-cfg['bale']['height'],
                upper_tilt_deg=bale_attitude(cfg, upper)['tilt_deg'],
                lower_tilt_deg=bale_attitude(cfg, lower)['tilt_deg'],
                lower_bottom_m=bale_attitude(cfg, lower)['bottom_height_m'])


def stack_ok(metrics):
    return (metrics['horizontal_offset_m'] < .15 and abs(metrics['center_height_error_m']) < .06
            and max(metrics['upper_tilt_deg'], metrics['lower_tilt_deg']) < 8.)


def valve(value, limit=.25, threshold=.001):
    value = clip(value, limit)
    return math.copysign(max(.06, abs(value)), value) if abs(value) > threshold else 0.


class Cycle:
    stack_offset_limit = .03
    def __init__(self, cfg, run, args):
        from gz.transport13 import Node
        from gz.msgs10.double_pb2 import Double
        from gz.msgs10.double_v_pb2 import Double_V
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.msgs10.twist_pb2 import Twist
        self.Double, self.Twist = Double, Twist
        self.cfg, self.run, self.args = cfg, run, args
        self.node, self.telemetry = Node(), Telemetry()
        self.callbacks = []
        for name in ['lift', 'tilt', 'contact', 'material_bale_1', 'material_bale_2']:
            callback = lambda m, n=name: self.telemetry.state(n, m)
            self.callbacks.append(callback)
            topic = ('/spear/material/'+name.removeprefix('material_') if name.startswith('material_')
                     else '/spear/contact/state' if name == 'contact' else f'/tractor/loader/{name}/state')
            self.node.subscribe(Double_V, topic, callback)
        self.node.subscribe(Pose_V, '/spear/world_poses', self.telemetry.pose)
        self.pubs = {n: self.node.advertise(f'/tractor/loader/{n}/valve', Double) for n in ['lift', 'tilt']}
        self.drive = self.node.advertise('/model/simple_tractor/cmd_vel', Twist)
        self.report = dict(outcome='not_started', passed=False, stages=[], run=str(run),
                           guidance='simulator truth; fixed straight route; no perception or SLAM')
        self.trace = (run/'trajectory.jsonl').open('w')
        self.phase, self.selected = 'startup', 'bale_1'
        self.now, self.dt, self.speed, self.commanded = 0., .05, 0., 0.
        self.previous_stamp, self.previous_x = None, None
        self.last_print = -10.
        self.last_commands = [0., 0., 0.]
        self.deadline = time.monotonic()+1200
        sys.path.insert(0, str(ROOT))
        from loader_model.geometry import resolve_frames
        model = ET.parse(run/'world.sdf').getroot().find("world/model[@name='simple_tractor']")
        frames = resolve_frames(model)
        self.dx = float(frames['attachment_carrier'][0, 3]-frames['loader_boom'][0, 3])
        self.dz = float(frames['attachment_carrier'][2, 3]-frames['loader_boom'][2, 3])

    def save(self):
        (self.run/'report.json').write_text(json.dumps(self.report, indent=2)+'\n')

    def command(self, requested=0., lift=0., tilt=0., immediate=False):
        self.commanded = 0. if immediate else self.commanded+clip(requested-self.commanded, .12*self.dt)
        msg = self.Twist()
        msg.linear.x = self.commanded
        self.drive.publish(msg)
        for name, value in [('lift', lift), ('tilt', tilt)]:
            self.pubs[name].publish(self.Double(data=value))
        self.last_commands = [self.commanded, lift, tilt]

    def refresh(self):
        while True:
            states, poses, stamp, received = self.telemetry.snapshot()
            if self.server.poll() is not None:
                raise RuntimeError('Gazebo exited; inspect server.log')
            if time.monotonic() > self.deadline:
                raise RuntimeError('Mission wall-time limit reached')
            if stamp is None or time.monotonic()-received > 2.:
                raise RuntimeError('World pose telemetry stale')
            if stamp != self.previous_stamp:
                break
            time.sleep(.005)
        required = ['attachment_carrier', 'simple_tractor', 'bale_1', 'bale_2']
        if not all(n in poses for n in required):
            raise RuntimeError('Incomplete world pose packet')
        for n in ['lift', 'tilt', 'contact', 'material_bale_1', 'material_bale_2']:
            index = 6 if n in ['lift', 'tilt'] else 0
            if n not in states or abs(states[n][index]-stamp) > .2:
                raise RuntimeError('Stale telemetry: '+n)
        self.states, self.poses, self.now = states, poses, stamp
        x = poses['simple_tractor'][0]
        if self.previous_stamp is not None:
            self.dt = stamp-self.previous_stamp
            self.speed = (x-self.previous_x)/self.dt
        self.previous_stamp, self.previous_x = stamp, x
        if states['contact'][2] > 0:
            raise RuntimeError('Unexpected native spear/bale collision')
        if any(self.attitude(n)['tilt_deg'] > 15 for n in ['bale_1', 'bale_2']):
            raise RuntimeError('Bale tilt exceeded 15 degrees')
        row = dict(time=stamp, phase=self.phase, selected=self.selected, poses=poses, states=states,
                   engagement=self.geometry(), stack=self.stack(), speed_m_s=self.speed,
                   previous_commands=self.last_commands)
        self.trace.write(json.dumps(row)+'\n')
        if stamp-self.last_print >= 2:
            print(f'{stamp:7.2f} {self.phase:25s} depth={self.geometry()["depth_m"]:.3f} '
                  f'bottom={self.attitude(self.selected)["bottom_height_m"]:.3f} '
                  f'x={poses[self.selected][0]:.3f}', flush=True)
            self.last_print = stamp

    def geometry(self):
        return engagement(self.cfg, self.poses['attachment_carrier'], self.poses[self.selected])

    def attitude(self, name):
        return bale_attitude(self.cfg, self.poses[name])

    def stack(self):
        return stack_metrics(self.cfg, self.poses['bale_1'], self.poses['bale_2'])

    def check_stack(self):
        if not stack_ok(self.stack()):
            raise RuntimeError('Stack stability/offset limit exceeded')

    def tip(self):
        a = self.cfg['attachment']
        return transform(self.poses['attachment_carrier'], [a['root_x']+a['spear_length'], 0., a['root_z']])

    def angle(self):
        axis = rotate(self.poses['attachment_carrier'][3:], [1., 0., 0.])
        return math.atan2(axis[2], axis[0])

    def leveling(self, lift=0.):
        tilt = tilt_tracking_command(-self.angle(), self.states['tilt'][1], self.states['lift'][1],
                                     45.*self.cfg['hydraulics']['speed_scale'])
        return 0., lift, valve(tilt)

    def align(self, height):
        q, qdot = self.states['lift'][:2]
        jac = boom_jacobian(self.dx, self.dz, q, 0.)
        if jac < .5:
            raise RuntimeError('Loader outside alignment kinematic range')
        goal = max(0., min(1.44, q+(height-self.tip()[2])/jac))
        return self.leveling(valve(4.*(goal-q)-qdot, threshold=.0006))

    def stage(self, name, control=lambda: (0., 0., 0.), done=None, timeout=40., dwell=None, guard=None):
        self.phase = name
        entry = dict(name=name, start_time=self.now, initial_poses=self.poses)
        self.report['stages'].append(entry)
        print('STAGE: '+name, flush=True)
        try:
            while True:
                self.refresh()
                if guard:
                    guard()
                if (done and done()) or (dwell is not None and self.now-entry['start_time'] >= dwell):
                    self.command()
                    entry.update(completed=True, end_time=self.now, final_poses=self.poses,
                                 depth_m=self.geometry()['depth_m'], stack=self.stack())
                    return
                if self.now-entry['start_time'] > timeout:
                    raise RuntimeError('Stage timed out: '+name)
                self.command(*control())
        finally:
            self.save()

    def stop_and_wait(self, name):
        stable = StableWindow(1.)
        self.stage(name, done=lambda: stable.update(self.now, abs(self.speed)<.01 and abs(self.commanded)<.005), timeout=15.)

    def require_carried(self, pair=False):
        if self.geometry()['min_overlap_m'] < .30:
            raise RuntimeError('Payload overlap below 0.30 m')
        if self.attitude(self.selected)['bottom_height_m'] < .12:
            raise RuntimeError('Carried payload too close to ground')
        if pair:
            self.check_stack()

    def insert(self, name):
        origin = self.poses[self.selected][0]
        target = self.args.pair_depth if self.selected == 'bale_2' else .60
        def guard():
            if self.poses[self.selected][0]-origin > .20:
                raise RuntimeError('Insertion pushed bale more than 0.20 m')
            if self.selected == 'bale_2':
                self.check_stack()
        self.stage(name, control=lambda: (approach_speed(target-self.geometry()['depth_m'], .20), 0., 0.),
                   done=lambda: self.geometry()['depth_m'] >= target-.01, timeout=60., guard=guard)
        self.stop_and_wait(name+'_stop')

    def raise_payload(self, name, bottom, pair=False):
        def guard():
            if self.geometry()['min_overlap_m'] < .30:
                raise RuntimeError('Payload overlap lost during lift')
            if pair:
                self.check_stack()
        self.stage(name, control=lambda: (0., .10, 0.) if pair else self.leveling(.10),
                   done=lambda: self.attitude(self.selected)['bottom_height_m'] >= bottom, timeout=70., guard=guard)
        self.stage(name+'_hold', dwell=2., guard=lambda: self.require_carried(pair))

    def translate_payload(self, name, x, pair=False):
        self.stage(name, control=lambda: (clip(.5*(x-self.poses[self.selected][0]), .30), 0., 0.),
                   done=lambda: abs(x-self.poses[self.selected][0]) < .02, timeout=80.,
                   guard=lambda: self.require_carried(pair))
        self.stop_and_wait(name+'_stop')

    def stack_alignment_error(self):
        return self.poses['bale_2'][0]-self.poses['bale_1'][0]

    def check_stack_precision(self):
        self.check_stack()
        if self.stack()['horizontal_offset_m'] > self.stack_offset_limit:
            raise RuntimeError(f'Settled stack offset exceeds {self.stack_offset_limit:.2f} m')

    def lower_and_align_stack(self):
        # Correct the boom arc while clear of the support, then stop all driving
        # before contact. Do not use wheel motion to drag a seated upper bale.
        support_z = self.poses['bale_2'][2]+self.cfg['bale']['height']/2
        def guard():
            if self.geometry()['min_overlap_m'] < .30:
                raise RuntimeError('Payload overlap lost during stack alignment')
            if self.attitude('bale_1')['bottom_height_m'] < support_z+.015:
                raise RuntimeError('Insufficient clearance for horizontal stack alignment')
        def control():
            error = self.stack_alignment_error()
            _, lift, tilt = self.leveling(-.06 if abs(error)<.015 else 0.)
            return clip(1.2*error, .06), lift, tilt
        self.stage('lower_with_alignment', control=control,
                   done=lambda: self.attitude('bale_1')['bottom_height_m'] <= support_z+.035,
                   timeout=40., guard=guard)
        self.stop_and_wait('stack_alignment_stop')
        stable = StableWindow(1.)
        self.stage('fine_align_stack',
                   control=lambda: (clip(1.2*self.stack_alignment_error(), .04), 0., 0.),
                   done=lambda: stable.update(self.now, abs(self.stack_alignment_error())<.003
                                               and abs(self.speed)<.005 and abs(self.commanded)<.005),
                   timeout=25., guard=guard)
        self.stop_and_wait('fine_align_stack_stop')

    def place(self, name, support_z, pair=False):
        def guard():
            if self.geometry()['min_overlap_m'] < .30:
                raise RuntimeError('Payload overlap lost before placement')
            if pair:
                self.check_stack()
        self.stage(name, control=lambda: (0., -.06, 0.) if pair else self.leveling(-.06),
                   done=lambda: self.attitude(self.selected)['bottom_height_m'] <= support_z+.02
                   and self.states['material_'+self.selected][5] <= -100., timeout=40., guard=guard)
        self.stage(name+'_settle', dwell=1.)

    def withdraw(self, name):
        origin = self.poses[self.selected][:2]
        def guard():
            self.check_stack()
            if math.hypot(*(self.poses[self.selected][i]-origin[i] for i in range(2))) > .15:
                raise RuntimeError('Withdrawal displaced stack more than 0.15 m')
        self.stage(name, control=lambda: (-approach_speed(self.geometry()['depth_m']+.30, .10), 0., 0.),
                   done=lambda: self.geometry()['depth_m'] <= -.29 and self.geometry()['min_overlap_m'] < .001,
                   timeout=45., guard=guard)
        self.stop_and_wait(name+'_stop')
        self.stage(name+'_verify', dwell=3., guard=guard)

    def execute(self):
        height = self.cfg['bale']['height']*.5
        stable = StableWindow(1.)
        self.stage('align_first', control=lambda: self.align(height),
                   done=lambda: stable.update(self.now, abs(self.tip()[2]-height)<.006 and abs(self.angle())<.008)
                   and self.now >= self.args.start_delay, timeout=60.)
        self.insert('insert_first')
        self.raise_payload('lift_first_above_second', self.cfg['bale']['height']+.18)
        self.translate_payload('approach_second', self.poses['bale_2'][0])
        self.lower_and_align_stack()
        self.place('place_on_second', self.cfg['bale']['height'])
        self.check_stack_precision()
        self.withdraw('withdraw_upper')
        self.check_stack_precision()
        self.report['stack_after_upper_withdrawal'] = self.stack()
        if self.args.stop_after == 'stack':
            self.report['outcome'] = 'stack_verified'
            return
        self.selected = 'bale_2'
        stable = StableWindow(1.)
        self.stage('align_lower', control=lambda: self.align(height),
                   done=lambda: stable.update(self.now, abs(self.tip()[2]-height)<.006 and abs(self.angle())<.008),
                   timeout=60., guard=self.check_stack)
        self.insert('insert_lower')
        self.raise_payload('lift_pair', .25, pair=True)
        self.translate_payload('carry_to_field_edge', self.args.drop_x, pair=True)
        self.place('place_pair_on_ground', 0., pair=True)
        self.withdraw('withdraw_pair')
        metrics = self.stack()
        error = abs(self.poses['bale_2'][0]-self.args.drop_x)
        if not stack_ok(metrics) or metrics['horizontal_offset_m'] > self.stack_offset_limit or abs(metrics['lower_bottom_m']) > .03 or error > .15:
            raise RuntimeError('Final placement outside tolerance')
        self.report.update(outcome='two_bale_cycle_completed', passed=True, final_stack=metrics, drop_error_m=error)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--close-on-finish', action='store_true')
    parser.add_argument('--stop-after', choices=['stack', 'complete'], default='complete')
    parser.add_argument('--pair-depth', type=float, default=.80, help='Lower-bale insertion target before lifting the pair (m)')
    parser.add_argument('--drop-x', type=float, default=12.)
    parser.add_argument('--start-delay', type=float, default=8.)
    args = parser.parse_args()
    if not .60 <= args.pair_depth <= .85:
        parser.error('pair-depth must be 0.60..0.85 m')
    if not 10.5 <= args.drop_x <= 13 or not math.isfinite(args.start_delay) or args.start_delay < 0:
        parser.error('drop-x must be 10.5..13 m; start-delay must be finite and nonnegative')
    cfg = json.loads(Path(__file__).with_name('config.json').read_text())
    cfg['friction'].update(bale_ground=.25, bale_spear=.10, bale_bale=.20)
    cfg['interaction']['cutting_force'] = 165.
    cfg['test']['insertion_fraction'] = .60/cfg['bale']['width']
    run = ROOT/'runs'/('two_bale_'+time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:6])
    run.mkdir(parents=True)
    (run/'config.json').write_text(json.dumps(cfg, indent=2)+'\n')
    generate(cfg, run/'world.sdf', sensors=not args.headless)
    tree = ET.parse(run/'world.sdf')
    world = tree.getroot().find('world')
    world.append(ET.fromstring(f'''<model name="field_edge_marker"><static>true</static><pose>{args.drop_x} 0 .003 0 0 0</pose><link name="marker"><visual name="target"><geometry><box><size>2.6 3.6 .003</size></box></geometry><material><ambient>0.1 0.5 0.1 1</ambient><diffuse>0.1 0.5 0.1 1</diffuse></material></visual></link></model>'''))
    tree.write(run/'world.sdf', encoding='unicode')
    (run/'settings.json').write_text(json.dumps(dict(vars(args), single_target_depth_m=.60, pair_target_depth_m=args.pair_depth, guidance='truth, straight +X route'), indent=2))
    hashes = {}
    for source in [*Path(__file__).resolve().parent.glob('*.py'), *Path(__file__).resolve().parent.glob('src/*'),
                   *Path(__file__).resolve().parent.glob('build/lib*.so'), ROOT/'src/LoaderHydraulics.cc',
                   ROOT/'src/HydraulicModel.hh', ROOT/'worlds/simple_tractor.sdf']:
        if source.is_file():
            data = source.read_bytes()
            relative = source.relative_to(ROOT)
            hashes[str(relative)] = hashlib.sha256(data).hexdigest()
            if source.suffix != '.so':
                saved = run/'source'/relative
                saved.parent.mkdir(parents=True, exist_ok=True)
                saved.write_bytes(data)
    (run/'source_sha256.json').write_text(json.dumps(hashes, indent=2))
    os.environ['GZ_PARTITION'] = 'two_bale_'+uuid.uuid4().hex
    cycle = Cycle(cfg, run, args)
    cmd = ['gz', 'sim', '-v', '3', '-r', '--physics-engine', 'gz-physics-dartsim-plugin', str(run/'world.sdf')]
    if args.headless:
        cmd.insert(2, '-s')
    else:
        gui = run/'gui.config'
        gui.write_text((ROOT/'worlds/autonomy_gui.config').read_text().replace(
            '6 -14 15 0 0.78 1.57', '7 -12 9 0 .55 1.57').replace('Autonomous bale approach', 'Two-bale handling cycle'))
        cmd[2:2] = ['--gui-config', str(gui)]
    print('RUN: '+str(run), flush=True)
    server = None
    try:
        with (run/'server.log').open('w') as log:
            server = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        cycle.server = server
        deadline = time.monotonic()+60
        while True:
            states, poses, stamp, received = cycle.telemetry.snapshot()
            ready = (all(n in states for n in ['lift','tilt','contact','material_bale_1','material_bale_2'])
                     and all(n in poses for n in ['attachment_carrier','simple_tractor','bale_1','bale_2'])
                     and all(p.has_connections() for p in [cycle.drive,*cycle.pubs.values()])
                     and time.monotonic()-received < 2.)
            if ready:
                break
            if server.poll() is not None or time.monotonic()>deadline:
                raise RuntimeError('Startup failed: telemetry or command connections missing')
            time.sleep(.1)
        cycle.refresh()
        cycle.execute()
    except KeyboardInterrupt:
        cycle.report.update(outcome='user_stopped', failed_phase=cycle.phase)
    except Exception as exc:
        cycle.report.update(outcome='failed', failed_phase=cycle.phase, error=str(exc))
        print('ERROR: '+str(exc), flush=True)
    finally:
        cycle.command(immediate=True)
        cycle.trace.close()
        cycle.save()
        print('RESULT: '+cycle.report['outcome']+' | '+str(run/'report.json'), flush=True)
        if server is not None and server.poll() is None:
            from gz.msgs10.world_control_pb2 import WorldControl
            from gz.msgs10.boolean_pb2 import Boolean
            cycle.node.request('/world/tractor_world/control', WorldControl(pause=True), WorldControl, Boolean, 500)
            if not args.headless and not args.close_on_finish:
                print('Scene retained. Close Gazebo or press Ctrl+C to finish.', flush=True)
                try:
                    while server.poll() is None:
                        time.sleep(.2)
                except KeyboardInterrupt:
                    pass
            if server.poll() is None:
                os.killpg(server.pid, signal.SIGINT)
                try:
                    server.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(server.pid, signal.SIGKILL)
                    server.wait()
        cycle.report['server_returncode'] = server.returncode if server else None
        cycle.save()
    return 0 if cycle.report['outcome'] in ['two_bale_cycle_completed','stack_verified'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
