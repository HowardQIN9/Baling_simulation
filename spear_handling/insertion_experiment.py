#!/usr/bin/env python3
"""Interactive A/B/C/D handling experiments, using simulator truth for control.

A: horizontal, no extra preload; B: downward, no extra preload;
C: angled entry, stop, lower boom to a force threshold, then neutral and drive.
D: detect slipping, stop, lower the boom, return to neutral, and retry.
Only initial alignment tracks world height/angle; insertion uses neutral hydraulics.
These labels are unrelated to validate.py's historical pickup cases.
"""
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
from geometry import engagement, bale_attitude, rotate, transform
from validate import Telemetry, tilt_tracking_command
from recovery import RecoveryAgent


def clip(value, limit):
    return max(-limit, min(limit, value))


def boom_jacobian(dx, dz, q, slope):
    """Derivative of carrier z - slope*x wrt lift; fixed world shaft angle."""
    return dx*math.cos(q)-dz*math.sin(q)+slope*(dx*math.sin(q)+dz*math.cos(q))



def approach_speed(remaining, maximum):
    """Slow before the waypoint, with margin for the 0.15 m/s² command ramp."""
    remaining = max(0., remaining)
    return min(maximum, .8*remaining, math.sqrt(2*.10*remaining))


class StableWindow:
    def __init__(self, duration):
        self.duration = duration
        self.since = None

    def update(self, now, condition):
        self.since = (now if self.since is None else self.since) if condition else None
        return self.since is not None and now-self.since >= self.duration


def operator_valves(phase, downward, target, align_lift=0., align_tilt=0.):
    """Neutral after alignment, except a slow boom-down command during preload.

    -0.06 is just outside the hydraulic command deadband. It is a valve
    opening, not a force or motion rate. Tilt stays neutral during lowering.
    """
    if phase == 'align':
        return align_lift, align_tilt
    if phase == 'preload' and downward < target:
        return -.06, 0.
    return 0., 0.


def startup_missing(states, poses, connections, now, received, wall_now):
    missing = ['state:'+n for n in ('lift', 'tilt', 'material', 'contact') if n not in states]
    missing += ['pose:'+n for n in ('attachment_carrier', 'bale_1', 'bale_2', 'simple_tractor') if n not in poses]
    missing += ['command:'+n for n, connected in connections.items() if not connected]
    if now is None or wall_now-received > 2.:
        missing.append('fresh_simulation_telemetry')
    return missing


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case', choices=['A', 'B', 'C', 'D'], required=True)
    parser.add_argument('--scene', choices=['insert', 'insert2', 'withdraw-ground', 'withdraw-bale', 'recover-pickup'], default='insert')
    parser.add_argument('--entry-height-fraction', type=float, default=.4)
    parser.add_argument('--shaft-mu', type=float, default=None, help='Insertion friction, fixed for the entire trial')
    parser.add_argument('--retry-speed', type=float, default=.1)
    parser.add_argument('--no-recovery', action='store_true', help='D baseline: same scene without reactive recovery')
    parser.add_argument('--recovery-action', choices=['boom', 'tilt'], default='boom')
    parser.add_argument('--recovery-max-tilt-deg', type=float, default=3.)
    parser.add_argument('--recovery-step', type=float, default=2000., help='Downward force increment per recovery, N')
    parser.add_argument('--recovery-cap', type=float, default=10000., help='Maximum recovery target, N; not a peak-force clamp')
    parser.add_argument('--recovery-attempts', type=int, default=5)
    parser.add_argument('--target-depth', type=float, default=.7, help='Desired insertion depth, not a minimum lifting-depth claim')
    parser.add_argument('--withdraw-depth', type=float, default=.7, help='Actual insertion depth for withdrawal preparation')
    parser.add_argument('--bale-mu', type=float, default=.2)
    parser.add_argument('--close-on-finish', action='store_true', help='Close GUI automatically after recording the result')
    parser.add_argument('--headless', action='store_true', help='No GUI; exit after recording')
    parser.add_argument('--angle-deg', type=float, default=5., help='Initial downward angle magnitude for B/C/D')
    parser.add_argument('--preload', type=float, default=300., help='Stop boom lowering at this total downward force in N for C; not maintained during driving')
    parser.add_argument('--ground-mu', type=float, default=.2)
    parser.add_argument('--cutting-force', type=float, default=None,
                        help='Cutting resistance in N per spear; default from config (60 N)')
    parser.add_argument('--speed', type=float, default=.50)
    parser.add_argument('--max-push', type=float, default=.15,
                        help='Stop after this bale displacement in metres (0, 1]')
    parser.add_argument('--start-delay', type=float, default=8.)
    args = parser.parse_args()
    for key in ('angle_deg', 'preload', 'ground_mu', 'speed', 'start_delay', 'recovery_step', 'recovery_cap', 'withdraw_depth', 'bale_mu', 'recovery_max_tilt_deg', 'entry_height_fraction', 'retry_speed', 'target_depth'):
        if not math.isfinite(getattr(args, key)) or getattr(args, key) < 0:
            parser.error(key+' must be finite and nonnegative')
    if not 0 < args.speed <= .50 or args.angle_deg > 8 or args.preload > 1000:
        parser.error('Use speed (0,.50] m/s, angle [0,8] degrees, preload [0,1000] N')
    if not math.isfinite(args.max_push) or not 0 < args.max_push <= 1.:
        parser.error('--max-push must be finite and in (0, 1] metres')
    if not 0 < args.recovery_step <= args.recovery_cap <= 10000 or not 1 <= args.recovery_attempts <= 5:
        parser.error('Recovery requires 0 < step <= cap <= 10000 N and 1–5 attempts')
    if not .3 <= args.target_depth <= .8:
        parser.error('--target-depth must be in [0.3,0.8] m')
    if not .15 <= args.withdraw_depth <= .7:
        parser.error('--withdraw-depth must be in [0.15, 0.7] m')
    if not 0 < args.recovery_max_tilt_deg <= 5:
        parser.error('--recovery-max-tilt-deg must be in (0,5]')
    if not .3 <= args.entry_height_fraction <= .6 or not 0 < args.retry_speed <= .5:
        parser.error('Entry height fraction must be [0.3,0.6]; retry speed (0,0.5]')
    pickup = args.scene == 'recover-pickup'
    if pickup and args.case != 'D':
        parser.error('recover-pickup requires case D')
    withdrawal = args.scene.startswith('withdraw')
    support_height = 0.
    cfg = json.loads((ROOT/'spear_handling/config.json').read_text())
    cfg['friction']['bale_ground'] = args.ground_mu
    cfg['friction']['bale_bale'] = args.bale_mu
    if args.shaft_mu is not None:
        if not math.isfinite(args.shaft_mu) or not 0 <= args.shaft_mu <= 1:
            parser.error('--shaft-mu must be in [0,1]')
        cfg['friction']['bale_spear'] = args.shaft_mu
    if args.cutting_force is not None:
        if not math.isfinite(args.cutting_force) or args.cutting_force < 0:
            parser.error('--cutting-force must be finite and nonnegative')
        cfg['interaction']['cutting_force'] = args.cutting_force
    angle = -math.radians(args.angle_deg) if args.case != 'A' else 0.
    load = args.preload if args.case == 'C' else 0.
    if args.scene == 'withdraw-bale':
        # Clear the entire boom-raising sweep before approaching the upper bale.
        cfg['test']['entry_x'] += .5
    support_height = cfg['bale']['height'] if args.scene == 'withdraw-bale' else 0.
    target = args.withdraw_depth if withdrawal else args.target_depth
    height = support_height+cfg['bale']['height'] * args.entry_height_fraction
    cfg['test']['insertion_fraction'] = target/cfg['bale']['width']
    for lib in ('BaleLoaderHydraulics', 'LoaderCylinderVisuals', 'SpearContact'):
        if not (ROOT/'spear_handling/build'/('lib'+lib+'.so')).exists():
            parser.error('Build spear_handling plugins first')
    run = ROOT/'runs'/('insertion_'+time.strftime('%Y%m%d_%H%M%S')+'_'+args.case+'_'+uuid.uuid4().hex[:6])
    run.mkdir(parents=True)
    settings = dict(case=args.case, scene=args.scene,
                    shaft_mu=cfg['friction']['bale_spear'], retry_speed_m_s=args.retry_speed,
                    partial_retreat_fraction=.5 if pickup else 0., partial_retreat_max_m=.20, retained_depth_m=.04,
                    lift_clearance_m=.25 if pickup else None, lift_hold_s=3. if pickup else None,
                    recovery_enabled=args.case == 'D' and not args.no_recovery,
                    recovery_target_policy='increase_from_previous_target_or_current_force',
                    recovery_action=args.recovery_action, recovery_max_tilt_deg=args.recovery_max_tilt_deg,
                    recovery_step_N=args.recovery_step, recovery_cap_N=args.recovery_cap,
                    recovery_attempts=args.recovery_attempts, bale_mu=args.bale_mu,
                    slip_window_s=.8, slip_travel_m=.03, slip_progress_ratio=.35,
                    recovery_max_tip_drop_m=.06, recovery_braking_m_s2=.5,
                    withdrawal_preparation_depth_m=target if withdrawal else None, shaft_elevation_deg=math.degrees(angle), preload_N=load,
                    cutting_force_N_per_spear=cfg['interaction']['cutting_force'],
                    bale_mass_kg=cfg['bale']['mass'],
                    ground_mu=args.ground_mu, speed_m_s=args.speed, target_depth_m=target,
                    initial_tip_height_m=height, initial_tip_height_fraction=args.entry_height_fraction, max_push_m=args.max_push, max_force_N=None,
                    preload_depth_m=.15 if load else None, preload_neutral_settle_s=1.,
                    preload_timeout_s=60., preload_lift_valve=-.06,
                    control_mode='neutral_during_insertion_v1',
                    preload_mode='total_force_threshold_then_neutral',
                    start_delay_s=args.start_delay, scope='Standalone handling scene; simulator-truth rule agent; no carry sequence')
    (run/'settings.json').write_text(json.dumps(settings, indent=2)+'\n')
    (run/'config.json').write_text(json.dumps(cfg, indent=2)+'\n')
    generate(cfg, run/'world.sdf', sensors=False)
    if args.scene in ('insert2', 'withdraw-bale'):
        tree = ET.parse(run/'world.sdf')
        world = tree.getroot().find('world')
        h = cfg['bale']['height']
        x = cfg['test']['entry_x']+cfg['bale']['width']/2
        # bale_1 always remains the handled target. bale_2 is upper load or support.
        z1, z2 = (h/2+.002, 1.5*h+.004) if args.scene == 'insert2' else (1.5*h+.004, h/2+.002)
        for name, z in [('bale_1', z1), ('bale_2', z2)]:
            world.find("model[@name='%s']/pose" % name).text = f'{x} 0 {z} 0 0 0'
        tree.write(run/'world.sdf', encoding='unicode')
    # Use measured SDF frames, not the old controller's 2.8 m / .5 rad geometry.
    sys.path.insert(0, str(ROOT))
    from loader_model.geometry import resolve_frames
    model = ET.parse(run/'world.sdf').getroot().find("world/model[@name='simple_tractor']")
    frames = resolve_frames(model)
    dx = float(frames['attachment_carrier'][0, 3]-frames['loader_boom'][0, 3])
    dz = float(frames['attachment_carrier'][2, 3]-frames['loader_boom'][2, 3])
    hashes = {}
    for source in [ROOT/'spear_handling/config.json', ROOT/'worlds/simple_tractor.sdf',
                   *Path(__file__).resolve().parent.glob('*.py'), *Path(__file__).resolve().parent.glob('src/*'),
                   ROOT/'loader_model/geometry.py', *Path(__file__).resolve().parent.glob('build/lib*.so')]:
        hashes[str(source.relative_to(ROOT))] = hashlib.sha256(source.read_bytes()).hexdigest()
    (run/'source_sha256.json').write_text(json.dumps(hashes, indent=2)+'\n')
    os.environ['GZ_PARTITION'] = 'insertion_'+uuid.uuid4().hex
    from gz.transport13 import Node
    from gz.msgs10.double_pb2 import Double
    from gz.msgs10.double_v_pb2 import Double_V
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.twist_pb2 import Twist
    from gz.msgs10.world_control_pb2 import WorldControl
    from gz.msgs10.boolean_pb2 import Boolean
    node, telemetry = Node(), Telemetry()
    callbacks = []
    for name, topic in [('lift', '/tractor/loader/lift/state'), ('tilt', '/tractor/loader/tilt/state'),
                        ('material', '/spear/material/bale_1'), ('contact', '/spear/contact/state')]:
        callback = lambda msg, n=name: telemetry.state(n, msg)
        callbacks.append(callback)
        node.subscribe(Double_V, topic, callback)
    node.subscribe(Pose_V, '/spear/world_poses', telemetry.pose)
    pubs = {n: node.advertise('/tractor/loader/'+n+'/valve', Double) for n in ('lift', 'tilt')}
    drive = node.advertise('/model/simple_tractor/cmd_vel', Twist)
    command = ['gz', 'sim', '-v', '3', '-r', '--physics-engine', 'gz-physics-dartsim-plugin']
    if args.headless:
        command += ['-s']
    else:
        gui = (ROOT/'worlds/autonomy_gui.config').read_text().replace('6 -14 15 0 0.78 1.57', '4 -9 4 0 0.30 1.57')
        gui = gui.replace('Autonomous bale approach', 'Insertion experiment '+args.case)
        (run/'gui.config').write_text(gui)
        command += ['--gui-config', str(run/'gui.config')]
    command += [str(run/'world.sdf')]
    agent = RecoveryAgent(args.recovery_step, args.recovery_cap, args.recovery_attempts, action=args.recovery_action, max_tilt_deg=args.recovery_max_tilt_deg, retreat_fraction=.5 if pickup else 0.)
    report = dict(recovery_events=agent.events, settings=settings, partition=os.environ['GZ_PARTITION'], outcome='not_started',
                  max_push_m=0., max_tilt_deg=0., max_downward_N=0., max_upward_N=0.,
                  max_abs_horizontal_force_N=0., max_depth_m=0., preload_reached=False, preload_lowering_commanded=False)
    server = None
    def stop():
        drive.publish(Twist())
        for pub in pubs.values():
            pub.publish(Double(data=0.))
    print('Experiment '+args.case+' / '+args.scene+' | '+str(run), flush=True)
    print('Down angle: %.1f deg | preload: %.0f N | ground mu: %.2f' % (-math.degrees(angle), load, args.ground_mu), flush=True)
    print('Bale mass: %.0f kg | insertion target: %.2f m | speed: %.2f m/s' % (cfg['bale']['mass'], target, args.speed), flush=True)
    print('Initial tip height: %.4f m (fraction %.2f above target bale bottom)' % (height, args.entry_height_fraction), flush=True)
    print('Hydraulics: neutral during driving; C preloads before insertion; D applies its selected recovery action only after detected slip.', flush=True)
    print('Bale displacement stop limit: %.2f m' % args.max_push, flush=True)
    print('Cutting resistance: %.0f N per spear (new material only)' % cfg['interaction']['cutting_force'], flush=True)
    with (run/'server.log').open('w') as log, (run/'trajectory.jsonl').open('w', buffering=1) as trace:
        try:
            server = subprocess.Popen(command, stdout=log, stderr=log, start_new_session=True)
            deadline = time.monotonic()+60
            next_status, next_resume = 0., time.monotonic()+3.
            progress_stamp, progress_wall = None, time.monotonic()
            report['startup_checks'] = []
            while True:
                states, poses, now, received = telemetry.snapshot()
                wall_now = time.monotonic()
                if server.poll() is not None:
                    raise RuntimeError('Gazebo exited during startup; see server.log')
                connections = dict(drive=drive.has_connections(), **{n: pub.has_connections() for n, pub in pubs.items()})
                missing = startup_missing(states, poses, connections, now, received, wall_now)
                if now != progress_stamp:
                    progress_stamp, progress_wall = now, wall_now
                if not missing:
                    print('Startup ready: telemetry and drive/lift/tilt connections verified.', flush=True)
                    break
                if wall_now >= next_status:
                    status = dict(missing=missing, sim_time=now, connections=connections)
                    report['startup_checks'].append(status)
                    print('Waiting for Gazebo: '+', '.join(missing), flush=True)
                    next_status = wall_now+5.
                # Resume only during startup when simulation time has not advanced.
                # Never override a user's pause once experiment control has begun.
                if wall_now >= next_resume and wall_now-progress_wall >= 2.:
                    ok, response = node.request('/world/tractor_world/control', WorldControl(pause=False), WorldControl, Boolean, 500)
                    report['startup_resume_ack'] = bool(ok and response.data)
                    next_resume = time.monotonic()+5.
                if wall_now > deadline:
                    report['startup_missing'] = missing
                    raise RuntimeError('Startup connection timeout; missing '+', '.join(missing)+'; see server.log')
                stop()
                time.sleep(.05)
            phase, phase_start = 'align', now
            last, next_print, velocity = now, now, 0.
            last_lift_valve = last_tilt_valve = 0.
            origin = None
            deadline = time.monotonic()+480
            ready_since = None
            stopped_window = StableWindow(1.)
            previous_tractor = list(poses['simple_tractor'])
            previous_pose_time = now
            withdrawal_origin = None
            while True:
                states, poses, now, received = telemetry.snapshot()
                if server.poll() is not None:
                    raise RuntimeError('Gazebo closed during experiment')
                if time.monotonic()-received > 2 or time.monotonic() > deadline:
                    raise RuntimeError('Telemetry stale or experiment wall-time limit')
                if any(abs(states[n][6]-now) > .2 for n in ('lift', 'tilt')) or abs(states['material'][0]-now) > .2:
                    raise RuntimeError('Telemetry timestamps out of sync')
                dt = min(.1, max(0., now-last))
                if dt == 0:
                    time.sleep(.01)
                    continue
                last = now
                tractor = poses['simple_tractor']
                measured_speed = math.dist(tractor[:2], previous_tractor[:2]) / (now-previous_pose_time)
                previous_tractor, previous_pose_time = list(tractor), now
                carrier, bale = poses['attachment_carrier'], poses['bale_1']
                a = cfg['attachment']
                tip = transform(carrier, [a['root_x']+a['spear_length'], 0., a['root_z']])
                axis = rotate(carrier[3:], [1., 0., 0.])
                actual_angle = math.atan2(axis[2], math.hypot(axis[0], axis[1]))
                g = engagement(cfg, carrier, bale)
                attitude = bale_attitude(cfg, bale)
                depth = g['depth_m']
                downward = -states['material'][5]  # Signed force on bale; not measured ground reaction.
                second = poses['bale_2']
                second_attitude = bale_attitude(cfg, second)
                stacked = (abs(abs(second[2]-bale[2])-cfg['bale']['height']) < .08
                           and abs(second[0]-bale[0]) < cfg['bale']['width']*.35
                           and abs(second[1]-bale[1]) < cfg['bale']['length']*.35
                           and second_attitude['tilt_deg'] < 10)
                supported = (abs(attitude['bottom_height_m']) < .08 if support_height == 0.
                             else stacked and abs(second_attitude['bottom_height_m']) < .08)
                push = 0. if origin is None else math.dist(origin[:2], bale[:2])
                for key, value in [('max_push_m', push), ('max_tilt_deg', attitude['tilt_deg']),
                                   ('max_downward_N', downward), ('max_upward_N', -downward),
                                   ('max_abs_horizontal_force_N', abs(states['material'][3])), ('max_depth_m', depth)]:
                    report[key] = max(report[key], value)
                # Decompose the existing world force; signedAxial includes cutting.
                material = states['material']
                axial_world = [material[13]*v for v in axis]
                transverse_world = [material[3+i]-axial_world[i] for i in range(3)]
                diagnostics = dict(target_tip_z_m=height if phase == 'align' else None,
                                   height_error_m=height-tip[2] if phase == 'align' else None,
                                   angle_error_deg=math.degrees(angle-actual_angle) if phase == 'align' else None,
                                   initial_angle_difference_deg=math.degrees(actual_angle-angle),
                                   axial_force_world_N=axial_world,
                                   transverse_force_world_N=transverse_world,
                                   cutting_force_N=material[16],
                                   signed_axial_friction_N=material[13]-material[16],
                                   lift_velocity_rad_s=states['lift'][1],
                                   tilt_relative_deg=math.degrees(states['tilt'][0]),
                                   tilt_hold_error_deg=math.degrees(states['tilt'][2]-states['tilt'][0]),
                                   tilt_pressure_bar=states['tilt'][4],
                                   applied_lift_valve=last_lift_valve,
                                   applied_tilt_valve=last_tilt_valve)
                row = dict(recovery_state=agent.state, supported_geometry=supported, stack_geometry_ok=stacked, time=now, phase=phase, depth_m=depth, push_m=push,
                           downward_N=downward, angle_deg=math.degrees(actual_angle),
                           tip=tip, tractor_speed_m_s=measured_speed,
                           commanded_speed_m_s=velocity, poses=poses, states=states,
                           engagement=g, attitude=attitude, diagnostics=diagnostics)
                trace.write(json.dumps(row)+'\n')
                report['final'] = row
                report['native_spear_bale_contacts'] = states['contact'][2]
                if states['contact'][2] > 0:
                    raise RuntimeError('Unexpected native spear/bale collision: material penetration is blocked; check collision masks')
                if now >= next_print:
                    print('%-8s depth=% .3f m | bale move=%.3f m | down=% .0f N | angle=% .2f deg' % (phase, depth, push, downward, math.degrees(actual_angle)), flush=True)
                    if args.case == 'D':
                        print('  recovery=%s | attempts=%d' % (agent.state, agent.attempts), flush=True)
                    next_print = now+1
                limits = dict(push=push > args.max_push, tilt=attitude['tilt_deg'] > (20 if phase in ('lift', 'lift_hold') else 10),
                              unintended_lift=phase not in ('lift', 'lift_hold') and attitude['bottom_height_m'] > support_height+.08,
                              stack_lost=args.scene in ('insert2', 'withdraw-bale') and not stacked)
                if origin is not None and any(limits.values()):
                    report['outcome'] = 'stopped_at_limit'
                    report['limits_triggered'] = [k for k, v in limits.items() if v]
                    break
                if phase == 'align':
                    aligned = abs(tip[2]-height) < .006 and abs(actual_angle-angle) < .008
                    ready_since = (ready_since if ready_since is not None else now) if aligned else None
                    if ready_since is not None and now-ready_since >= 1. and now-phase_start >= max(3., args.start_delay):
                        origin = list(bale)
                        report['insertion_origin'] = origin
                        phase, phase_start = ('engage' if load else 'insert'), now
                    elif now-phase_start > 35:
                        raise RuntimeError('Could not align tip height and angle; driving blocked')
                elif phase == 'engage' and g['min_overlap_m'] >= .15-.005:
                    phase, phase_start = 'settle', now
                elif phase == 'settle':
                    if stopped_window.update(now, measured_speed < .01 and velocity < .005):
                        phase, phase_start = 'preload', now
                        report['preload_entry_downward_N'] = downward
                    elif now-phase_start > 15.:
                        report['outcome'] = 'vehicle_not_stopped'
                        break
                elif phase == 'preload':
                    if downward >= load:
                        report['preload_reached'] = True
                        report['preload_threshold_downward_N'] = downward
                        phase, phase_start = 'preload_hold', now
                    elif now-phase_start >= 60.:
                        report['outcome'] = 'preload_not_reached'
                        break
                elif phase == 'preload_hold' and now-phase_start >= 1.:
                    report['preload_after_neutral_N'] = downward
                    phase, phase_start = 'insert', now
                elif phase == 'insert' and depth >= target-.012 and agent.state == 'drive':
                    phase, phase_start = ('prepare_stop' if withdrawal else 'hold'), now
                    stopped_window = StableWindow(1.)
                elif phase == 'prepare_stop':
                    if stopped_window.update(now, measured_speed < .01 and abs(velocity) < .005):
                        if not supported:
                            report['outcome'] = 'withdrawal_support_missing'
                            break
                        withdrawal_origin = list(bale)
                        report['withdrawal_start_depth_m'] = depth
                        report['withdrawal_origin'] = withdrawal_origin
                        agent.monitor.reset()
                        phase, phase_start = 'withdraw', now
                    elif now-phase_start > 15.:
                        report['outcome'] = 'vehicle_not_stopped'
                        break
                elif phase == 'withdraw' and depth <= -.09 and g['min_overlap_m'] < .001:
                    phase, phase_start = 'withdraw_hold', now
                elif phase == 'withdraw_hold' and now-phase_start >= 2.:
                    report['outcome'] = 'withdrawn' if supported else 'withdrawal_support_missing'
                    break
                elif phase == 'hold' and now-phase_start >= 2:
                    if pickup:
                        if measured_speed >= .01 or abs(velocity) >= .005:
                            continue
                        report['insertion_complete_depth_m'] = depth
                        phase, phase_start = 'lift', now
                    else:
                        report['outcome'] = 'target_reached'
                        break
                elif phase == 'lift':
                    if g['min_overlap_m'] < .25:
                        report['outcome'] = 'pickup_lost_engagement'
                        break
                    if attitude['bottom_height_m'] >= .25:
                        phase, phase_start = 'lift_hold', now
                        report['lift_reached_clearance_m'] = attitude['bottom_height_m']
                    elif now-phase_start > 20.:
                        report['outcome'] = 'pickup_lift_timeout'
                        break
                elif phase == 'lift_hold':
                    if attitude['bottom_height_m'] < .20 or g['min_overlap_m'] < .25:
                        report['outcome'] = 'pickup_not_retained'
                        break
                    if now-phase_start >= 3.:
                        report['outcome'] = 'recovered_and_lifted' if agent.attempts else 'lifted_without_recovery'
                        report['retained_clearance_m'] = attitude['bottom_height_m']
                        break
                if phase in ('engage', 'insert', 'withdraw') and now-phase_start > (120 if args.case == 'D' else 45):
                    report['outcome'] = 'motion_timeout'
                    break
                recovery_drive, recovery_valve = 1., 0.
                if withdrawal_origin is not None:
                    report['withdrawal_bale_displacement_m'] = math.dist(withdrawal_origin[:2], bale[:2])
                if args.case == 'D' and not args.no_recovery and phase in ('insert', 'withdraw'):
                    recovery_drive, recovery_valve = agent.tick(
                        now, tractor[0], bale[0], depth, -1 if phase == 'withdraw' else 1,
                        measured_speed, velocity, downward, tip[2], g['min_overlap_m'], supported, states['lift'][0], states['tilt'][0])
                    report['recovery_attempts_used'] = agent.attempts
                    if agent.failure:
                        report['outcome'] = agent.failure
                        break
                align_lift = align_tilt = 0.
                if phase == 'align':
                    q, qdot = states['lift'][:2]
                    j = boom_jacobian(dx, dz, q, 0.)
                    if j < .5:
                        raise RuntimeError('Loader outside alignment kinematic range')
                    qgoal = max(0., min(1.44, q+(height-tip[2])/j))
                    align_lift = clip(4.*(qgoal-q)-qdot, .35)
                    if abs(align_lift) < .06:
                        align_lift = math.copysign(.06, align_lift) if abs(align_lift) > .0006 else 0.
                    align_tilt = clip(tilt_tracking_command(angle-actual_angle, states['tilt'][1], qdot,
                                     45.*cfg['hydraulics']['speed_scale']), .25)
                    if abs(align_tilt) < .06:
                        align_tilt = math.copysign(.06, align_tilt) if abs(align_tilt) > .001 else 0.
                last_lift_valve, last_tilt_valve = operator_valves(
                    phase, downward, load, align_lift, align_tilt)
                if recovery_valve:
                    last_lift_valve, last_tilt_valve = agent.valves(recovery_valve)
                if phase == 'lift':
                    last_lift_valve = .10
                if phase == 'preload' and last_lift_valve < 0:
                    report['preload_lowering_commanded'] = True
                pubs['lift'].publish(Double(data=last_lift_valve))
                pubs['tilt'].publish(Double(data=last_tilt_valve))
                remaining = .15-g['min_overlap_m'] if phase == 'engage' else target-depth
                speed_limit = min(args.speed, .1) if withdrawal and phase == 'insert' else args.speed
                if pickup and agent.attempts:
                    speed_limit = min(speed_limit, args.retry_speed)
                requested = approach_speed(remaining, speed_limit) if phase in ('engage', 'insert') else 0.
                if phase == 'withdraw':
                    requested = -approach_speed(depth+.10, min(args.speed, .12))
                requested *= recovery_drive
                if agent.state == 'retreat':
                    requested = -min(.08, max(.01, .8*(depth-agent.retreat_goal)))
                ramp = .5 if agent.state in ('brake', 'retreat_brake') else .15
                velocity += clip(requested-velocity, ramp*dt)
                msg = Twist(); msg.linear.x = velocity; drive.publish(msg)
                time.sleep(.015)
        except KeyboardInterrupt:
            report['outcome'] = 'user_stopped'
        except Exception as exc:
            report['outcome'], report['error'] = 'runtime_error', str(exc)
            print('ERROR: '+str(exc), flush=True)
        finally:
            stop()
            (run/'report.json').write_text(json.dumps(report, indent=2)+'\n')
            print('RESULT: '+report['outcome']+' | '+str(run/'report.json'), flush=True)
            print('Max bale displacement: %.3f m | max depth: %.3f m | down force peak: %.0f N' % (report['max_push_m'], report['max_depth_m'], report['max_downward_N']), flush=True)
            if server is not None and server.poll() is None:
                try:
                    ok, response = node.request('/world/tractor_world/control', WorldControl(pause=True), WorldControl, Boolean, 2000)
                    report['paused_for_inspection'] = bool(ok and response.data)
                except Exception as exc:
                    report['pause_error'] = str(exc)
            if not args.headless and not args.close_on_finish and report['outcome'] != 'runtime_error' and server is not None and server.poll() is None:
                print('Scene retained. Close Gazebo or press Ctrl+C here to finish.', flush=True)
                try:
                    while server.poll() is None:
                        stop(); time.sleep(.1)
                except KeyboardInterrupt:
                    pass
            if server is not None and server.poll() is None:
                os.killpg(server.pid, signal.SIGINT)
                try:
                    server.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(server.pid, signal.SIGKILL); server.wait()
            report['server_exit'] = None if server is None else server.returncode
            (run/'report.json').write_text(json.dumps(report, indent=2)+'\n')
    return 1 if report['outcome'] == 'runtime_error' else 0


if __name__ == '__main__':
    raise SystemExit(main())
