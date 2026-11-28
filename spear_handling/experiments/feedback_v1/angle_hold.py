"""Terrain and tilt control for the opt-in paired angle-hold experiment."""
from copy import deepcopy
import math
import xml.etree.ElementTree as ET


def add_pitch_track(world, plan, disturbance_deg):
    """Raise or lower front-axle support while leaving the bale on its flat field."""
    link = world.find("model[@name='ground']/link")
    original = link.find("collision")
    dimensions = list(map(float, original.findtext("geometry/box/size").split()))
    width, thickness = dimensions[1:]
    half_length = dimensions[0] / 2
    start, plateau, end, flat = plan["terrain_x_m"]
    height = plan["wheelbase_m"] * math.tan(math.radians(disturbance_deg))
    points = [(-half_length, 0.), (start, 0.), (plateau, height),
              (end, height), (flat, 0.), (half_length, 0.)]
    link.remove(original)
    for i, ((x0, z0), (x1, z1)) in enumerate(zip(points, points[1:])):
        slope = math.atan2(z1-z0, x1-x0)
        collision = deepcopy(original)
        collision.set("name", f"pitch_ground_{i}")
        collision.find("geometry/box/size").text = f"{math.hypot(x1-x0, z1-z0)} {width} {thickness}"
        pose = ET.Element("pose")
        # The existing ground link is translated down by half the box thickness.
        x = (x0+x1)/2 + thickness/2*math.sin(slope)
        z = (z0+z1)/2 + thickness/2*(1-math.cos(slope))
        pose.text = f"{x} 0 {z} 0 {-slope} 0"
        collision.insert(0, pose)
        link.append(collision)


class TiltHold:
    """Apply bounded angle corrections with neutral holding between pulses."""

    def __init__(self, plan):
        self.plan = plan
        self.pulse_until = self.next_pulse = 0.
        self.command = 0.

    def update(self, now, angle, angle_rate):
        prediction = angle + self.plan["lookahead_s"] * angle_rate
        if now < self.pulse_until:
            if self.command * prediction > 0 or abs(prediction) < math.radians(.10):
                self.pulse_until = now
                return 0.
            return self.command
        if now < self.next_pulse or abs(prediction) < math.radians(self.plan["deadband_deg"]):
            return 0.
        opening = min(self.plan["valve_limit"], max(.08, 5. * abs(prediction)))
        self.command = -math.copysign(opening, prediction)
        self.pulse_until = now + self.plan["pulse_s"]
        self.next_pulse = self.pulse_until + self.plan["neutral_s"]
        return self.command
