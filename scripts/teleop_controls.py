"""Keyboard targets and bounded command rates, independent of Gazebo Transport."""
import math


def approach(value, target, rate, dt):
    step = rate * max(0., min(dt, .1))
    return value + max(-step, min(step, target-value))


class Controls:
    def __init__(self):
        self.target = dict(speed=0., steering=0., lift=0., tilt=0., grip=0.)
        self.value = self.target.copy()

    def key(self, key, spear=False):
        changes = {'w': ('speed', .05), 's': ('speed', -.05),
                   'a': ('steering', .04), 'd': ('steering', -.04),
                   'u': ('lift', .10), 'j': ('lift', -.10),
                   'i': ('tilt', .10), 'k': ('tilt', -.10)}
        if key in changes:
            name, delta = changes[key]
            limit = {'speed': 1.5, 'steering': .5, 'lift': 1., 'tilt': 1.}[name]
            self.target[name] = max(-limit, min(limit, self.target[name]+delta))
        elif key == 'c':
            self.target['steering'] = 0.
        elif key in ('o', 'p') and not spear:
            self.target['grip'] = -1. if key == 'o' else 1.
        elif key == 'n':
            for name in ('lift', 'tilt', 'grip'):
                self.target[name] = self.value[name] = 0.
        elif key == ' ':
            for name in self.target:
                self.target[name] = self.value[name] = 0.

    def step(self, dt):
        for name, rate in [('speed', .3), ('steering', .2),
                           ('lift', .5), ('tilt', .5), ('grip', 1.)]:
            self.value[name] = approach(self.value[name], self.target[name], rate, dt)
        v = self.value
        # Convert a ramped center steering angle to the Ackermann Twist input.
        # Keeping curvature bounded avoids a yaw/speed singularity near rest.
        yaw = v['speed'] * math.tan(v['steering']) / 2.642
        return v['speed'], yaw, v['lift'], v['tilt'], v['grip']
