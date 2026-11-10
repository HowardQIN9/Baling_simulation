"""Simulator-truth progress monitor and bounded operator-style recovery.

Thresholds are experiment settings, not calibrated physical constants.
"""
from collections import deque
import math


class SlipMonitor:
    def __init__(self, window=.8, travel=.03, progress_ratio=.35):
        self.window, self.travel, self.progress_ratio = window, travel, progress_ratio
        self.samples = deque()

    def reset(self):
        self.samples.clear()

    def update(self, now, tractor_x, bale_x, depth, direction):
        self.samples.append((now, tractor_x, bale_x, depth))
        while len(self.samples) > 1 and self.samples[1][0] <= now-self.window:
            self.samples.popleft()
        start = self.samples[0]
        travel = direction*(tractor_x-start[1])
        following = direction*(bale_x-start[2])
        progress = direction*(depth-start[3])
        ready = now-start[0] >= self.window-1e-6
        slip = ready and travel >= self.travel and following >= self.travel/2 and progress < self.progress_ratio*travel
        return dict(slip=slip, window_s=now-start[0], vehicle_travel_m=travel,
                    bale_follow_m=following, progress_m=progress)


class RecoveryAgent:
    def __init__(self, step=300., cap=1000., attempts=3, max_drop=.06, action='boom', max_tilt_deg=3., retreat_fraction=0., retain_depth=.04):
        self.step, self.cap, self.limit, self.max_drop = step, cap, attempts, max_drop
        if action not in ('boom', 'tilt'):
            raise ValueError('Unknown recovery action')
        self.action, self.max_tilt = action, math.radians(max_tilt_deg)
        self.retreat_fraction, self.retain_depth = retreat_fraction, retain_depth
        self.retracted = False
        self.monitor = SlipMonitor()
        self.state = 'drive'
        self.events = []
        self.attempts = 0
        self.failure = None
        self.target = 0.
        self.stopped_since = None
        self.pending_assessment = False

    def tick(self, now, tractor_x, bale_x, depth, direction, speed, commanded_speed,
             downward, tip_z, overlap, supported, lift_position=None, tilt_position=None):
        if self.failure:
            return 0., 0.
        if self.state == 'drive':
            metrics = self.monitor.update(now, tractor_x, bale_x, depth, direction)
            if self.pending_assessment and metrics['window_s'] >= .8 and metrics['vehicle_travel_m'] >= .03:
                self.events.append(dict(time=now, event='retry_assessment', attempt=self.attempts,
                                        progress_restored=not metrics['slip'] and metrics['progress_m'] >= .35*metrics['vehicle_travel_m'], **metrics))
                self.pending_assessment = False
            if not metrics['slip']:
                return 1., 0.
            if self.attempts >= self.limit:
                self.failure = 'recovery_exhausted'
                return 0., 0.
            self.attempts += 1
            self.retracted = False
            self.events.append(dict(time=now, event='slip_detected', attempt=self.attempts,
                                    operation='insert' if direction > 0 else 'withdraw', **metrics))
            self.state, self.started, self.stopped_since = 'brake', now, None
        if self.state == 'brake':
            stopped = speed < .01 and abs(commanded_speed) < .005
            self.stopped_since = (now if self.stopped_since is None else self.stopped_since) if stopped else None
            if self.stopped_since is not None and now-self.stopped_since >= 1.:
                if not supported:
                    self.failure = 'recovery_support_missing'
                elif overlap < .02:
                    self.failure = 'recovery_insufficient_engagement'
                elif self.retreat_fraction and direction > 0 and not self.retracted:
                    self.retreat_goal = max(self.retain_depth, depth-min(.20, depth*self.retreat_fraction))
                    if depth-self.retreat_goal < .005:
                        self.failure = 'recovery_too_shallow_to_retreat'
                    else:
                        self.state, self.started = 'retreat', now
                        self.retreat_x = tractor_x
                        self.events.append(dict(time=now, event='partial_retreat', attempt=self.attempts,
                                                start_depth_m=depth, target_depth_m=self.retreat_goal))
                elif downward >= self.cap or self.target >= self.cap:
                    self.failure = 'recovery_force_budget_exhausted'
                else:
                    self.target = min(self.cap, max(self.target, downward, 0.)+self.step)
                    self.start_z = tip_z
                    self.start_tilt = tilt_position
                    self.state, self.started = 'press', now
                    self.events.append(dict(time=now, event='lower_boom' if self.action == 'boom' else 'tilt_down', attempt=self.attempts, action=self.action,
                                            entry_downward_N=downward, target_downward_N=self.target))
            elif now-self.started > 15.:
                self.failure = 'recovery_stop_timeout'
            return 0., 0.
        if self.state == 'retreat':
            if overlap < .02:
                self.failure = 'recovery_retreat_lost_engagement'
                return 0., 0.
            if depth <= self.retreat_goal+.003:
                self.state, self.started, self.stopped_since = 'retreat_brake', now, None
                self.events.append(dict(time=now, event='retreat_depth_reached', attempt=self.attempts, depth_m=depth))
                return 0., 0.
            if now-self.started > 12. or self.retreat_x-tractor_x > .3:
                self.failure = 'recovery_retreat_no_progress'
                return 0., 0.
            return -1., 0.
        if self.state == 'retreat_brake':
            stopped = speed < .01 and abs(commanded_speed) < .005
            self.stopped_since = (now if self.stopped_since is None else self.stopped_since) if stopped else None
            if self.stopped_since is not None and now-self.stopped_since >= 1.:
                self.retracted = True
                self.state, self.started = 'brake', now
                self.stopped_since = now-1.
            elif now-self.started > 15.:
                self.failure = 'recovery_stop_timeout'
            return 0., 0.
        if self.state == 'press':
            if not supported:
                self.failure = 'recovery_support_missing'
            elif downward >= self.target:
                self.state, self.started = 'neutral', now
                self.events.append(dict(time=now, event='return_to_neutral', attempt=self.attempts,
                                        downward_N=downward, boom_tip_drop_m=self.start_z-tip_z))
            elif self.action == 'boom' and lift_position is not None and lift_position <= .0001:
                self.failure = 'recovery_boom_lower_limit'
            elif self.action == 'tilt' and (tilt_position is None or self.start_tilt is None):
                self.failure = 'recovery_tilt_telemetry_missing'
            elif self.action == 'tilt' and (tilt_position <= -.65+.0001 or self.start_tilt-tilt_position >= self.max_tilt):
                self.failure = 'recovery_tilt_limit'
            elif self.start_z-tip_z >= self.max_drop or now-self.started > 15.:
                self.failure = 'recovery_press_limit'
            else:
                return 0., -.06
            return 0., 0.
        if self.state == 'neutral':
            if now-self.started >= 1.:
                self.state = 'drive'
                self.monitor.reset()
                self.pending_assessment = True
                self.events.append(dict(time=now, event='retry', attempt=self.attempts, downward_N=downward))
            return 0., 0.
        return 1., 0.

    def valves(self, press_command):
        """Route the action to one valve only; the other remains neutral."""
        return (press_command, 0.) if self.action == 'boom' else (0., press_command)
