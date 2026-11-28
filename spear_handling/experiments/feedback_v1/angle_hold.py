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


def hold_valve(angle, tilt_rate, platform_rate, hydraulic_scale, plan):
    """Compensate chassis pitch and lift motion through the existing tilt valve."""
    desired = -platform_rate
    area = math.pi * (.05**2 - (.03**2 if desired < 0 else 0.)) / 4
    feedforward = desired * 2 * area * .18 / (45 * hydraulic_scale / 60000)
    raw = -plan["tilt_kp_per_rad"] * angle + .6 * (desired - tilt_rate) + feedforward
    if abs(raw) < plan["valve_command_threshold"]:
        return 0.
    return math.copysign(min(plan["valve_limit"], max(.06, abs(raw))), raw)
