"""One headless Phase 0 trial using the repository's generated loader world."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "spear_handling"))
sys.path.insert(0, str(ROOT))

from generate import generate
from geometry import bale_attitude, engagement, rotate, transform
from insertion_experiment import StableWindow, approach_speed, boom_jacobian, clip
from loader_model.geometry import resolve_frames
from validate import Telemetry, tilt_tracking_command
from angle_hold import TiltHold, add_pitch_track


FIELDS = ("time_s", "vehicle_advance_m", "bale_displacement_m", "depth_m",
          "spear_angle_deg", "arm_angle_deg", "axial_force_on_spear_n",
          "fn_ground_truth_n", "fn_cylinder_n", "ground_normal_n",
          "lift_effort_nm", "lift_pressure_bar", "lift_valve", "tilt_valve",
          "drive_command_m_s", "bottom_height_m", "state", "cutting_n",
          "tine_friction_n", "wall_normal_n", "shaft_overlap_m", "actual_speed_m_s",
          "bale_speed_m_s", "ground_fx_n", "material_fx_n", "material_fz_n",
          "tilt_effort_nm", "fn_two_cylinder_n", "fx_two_cylinder_n",
          "tractor_pitch_deg", "estimated_spear_angle_deg", "tilt_joint_deg")

# /spear/material/bale_1 starts with the timestamp and entity ID.
SIGNED_AXIAL = 13
WALL_NORMAL = 14
CUTTING = 16


def extended_profile(config, run):
    """Use the existing speed-based selection unless a trial selects a profile."""
    profile = run.get("drive_profile")
    if profile:
        if profile not in ("legacy", "extended"):
            raise ValueError(f"Unknown drive profile: {profile}")
        return profile == "extended"
    baseline = config["fixed"]["speed_m_s"]
    return run.get("max_speed_cmd", baseline) > baseline


def make_world(config, run, path):
    model = json.loads(json.dumps(config["model"]))
    model["friction"]["bale_ground"] = run["mu_g"]
    model["interaction"]["cutting_force"] = run["f_cut_per_tine"]
    model["test"]["bale_y"] += run["pert_lateral_m"]
    model["bale"]["mass"] = run["bale_mass"]
    if "confinement_per_m" in run:
        model["interaction"]["confinement_per_m"] = float(run["confinement_per_m"])
    stiffness_scale = run.get("transverse_stiffness_scale", 1.)
    if stiffness_scale <= 0 or not math.isfinite(stiffness_scale):
        raise ValueError("Transverse stiffness scale must be positive and finite")
    model["interaction"]["transverse_stiffness"] *= stiffness_scale
    generate(model, path)
    tree = ET.parse(path)
    world = tree.getroot().find("world")
    world.remove(world.find("model[@name='bale_2']"))
    plugin = world.find("plugin[@name='spear_handling::SpearContact']")
    ET.SubElement(plugin, "feedback_v1_telemetry").text = "true"
    if run.get("force_logging"):
        ET.SubElement(plugin, "feedback_v1_force_log").text = str(path.parent.resolve())
    tractor = world.find("model[@name='simple_tractor']")
    maximum = run.get("max_speed_cmd", config["fixed"]["speed_m_s"])
    if extended_profile(config, run):
        # Extra run-up at the existing experiment acceleration.
        ET.SubElement(tractor, "pose").text = f"{-maximum**2 / .30} 0 0 0 0 0"
    if run.get("contact_plugin"):
        plugin.set("filename", run["contact_plugin"])
    if run.get("cutting_v0_mm_s"):
        if not run.get("contact_plugin"):
            raise ValueError("Velocity regularization requires the separate prototype plugin")
        ET.SubElement(plugin, "phase16_cutting_v0_m_s").text = str(run["cutting_v0_mm_s"] / 1000)
    if run.get("pitch_disturbance_deg"):
        add_pitch_track(world, config["angle_hold"], run["pitch_disturbance_deg"])
    tree.write(path, encoding="unicode")
    frames = resolve_frames(tractor)
    arm = frames["attachment_carrier"][:3, 3] - frames["loader_boom"][:3, 3]
    gravity = abs(float(world.findtext("gravity", "0 0 -9.8").split()[2]))
    hydraulic = tractor.find("plugin[@name='bale_sim::LoaderHydraulics']")
    relief = float(hydraulic.findtext("relief_pressure_bar"))
    lift = hydraulic.find("lift")
    carrier_x = frames["attachment_carrier"][:3, 0]
    mount_pitch = math.atan2(carrier_x[2], math.hypot(*carrier_x[:2]))
    return model, float(arm[0]), float(arm[2]), gravity, float(lift.findtext("lower")), relief, mount_pitch


def measure(config, run, path, writer, report):
    from gz.msgs10.double_pb2 import Double
    from gz.msgs10.double_v_pb2 import Double_V
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.twist_pb2 import Twist
    from gz.transport13 import Node

    model, *geometry = make_world(config, run, path / "world.sdf")
    fixed = config["fixed"]
    node = Node()
    telemetry = Telemetry()

    topics = {"pose": (Pose_V, "/spear/world_poses", telemetry.pose)}
    for key, topic in (("lift", "/tractor/loader/lift/state"), ("tilt", "/tractor/loader/tilt/state"),
                       ("material", "/spear/material/bale_1"), ("ground", "/feedback_v1/ground_force")):
        topics[key] = (Double_V, topic, lambda msg, name=key: telemetry.state(name, msg))
    for message, topic, callback in topics.values():
        node.subscribe(message, topic, callback)
    valves = [node.advertise(f"/tractor/loader/{key}/valve", Double) for key in ("lift", "tilt")]
    drive = node.advertise("/model/simple_tractor/cmd_vel", Twist)

    def command(speed=0., boom=0., tilt=0.):
        drive_message = Twist()
        drive_message.linear.x = speed
        drive.publish(drive_message)
        for publisher, value in zip(valves, (boom, tilt)):
            publisher.publish(Double(data=value))

    cmd = ["gz", "sim", "-v", "3", "-r", "-s", "--seed", str(run["seed"]),
           "--physics-engine", "gz-physics-dartsim-plugin", str(path / "world.sdf")]
    with (path / "server.log").open("w") as log:
        server = subprocess.Popen(cmd, stdout=log, stderr=log, start_new_session=True)
        try:
            deadline = time.monotonic() + config.get("startup_timeout_s", 60)
            refresh = time.monotonic() + 2.
            ready_from = None
            report["readiness_refreshes"] = 0
            while time.monotonic() < deadline:
                states, poses, now, received = telemetry.snapshot()
                if server.poll() is not None:
                    raise RuntimeError("Gazebo exited during startup. See server.log.")
                missing = {"lift", "tilt", "material", "ground"} - states.keys()
                missing |= {"attachment_carrier", "bale_1", "simple_tractor"} - poses.keys()
                if now is None or time.monotonic() - received > 2.:
                    missing.add("fresh pose")
                missing.update(name + " connection" for name, publisher in
                               zip(("drive", "lift valve", "tilt valve"), [drive, *valves])
                               if not publisher.has_connections())
                if not missing:
                    command()
                    ready_from = now if ready_from is None else ready_from
                    if now - ready_from >= .10:
                        break
                else:
                    ready_from = None
                if time.monotonic() >= refresh:
                    refresh_topics = missing & topics.keys()
                    if "fresh pose" in missing:
                        refresh_topics.add("pose")
                    for key in refresh_topics:
                        message, topic, callback = topics[key]
                        node.unsubscribe(topic)
                        node.subscribe(message, topic, callback)
                    if any(key.endswith(" connection") for key in missing):
                        # Reissue discovery for unmatched command publishers.
                        valves.clear()
                        drive = None
                        valves.extend(node.advertise(f"/tractor/loader/{key}/valve", Double)
                                      for key in ("lift", "tilt"))
                        drive = node.advertise("/model/simple_tractor/cmd_vel", Twist)
                    report["readiness_refreshes"] += 1
                    refresh = time.monotonic() + 2.
                time.sleep(.01)
            else:
                report["startup_timeout"] = True
                raise RuntimeError(f"Startup timeout. Missing: {sorted(missing)}")
            return control(config, run, model, geometry,
                           telemetry, server, command, writer, report)
        finally:
            command()
            if server.poll() is None:
                os.killpg(server.pid, signal.SIGINT)
                try:
                    server.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(server.pid, signal.SIGKILL)
                    server.wait()


def control(config, run, model, geometry, telemetry, server, command, writer, report):
    from collections import deque
    dx, dz, gravity, lower, pressure_limit, mount_pitch = geometry
    fixed = config["fixed"]
    height = model["bale"]["height"] * run.get("height_fraction", fixed["height_fraction"]) + run["pert_height_m"]
    angle = math.radians(run.get("entry_angle_cmd_deg", fixed["angle_deg"]) + run["pert_angle_deg"])
    maximum = run.get("max_speed_cmd", fixed["speed_m_s"])
    extended = extended_profile(config, run)
    weight = run["bale_mass"] * gravity
    attachment = model["attachment"]
    target = run.get("target_depth_m", fixed["target_depth_m"])
    resistance = run["run_id"].startswith(("p0_resistance", "p0_lift_check", "p05_resistance"))
    required_depth = target if resistance else target - fixed["depth_tolerance_m"]
    lift_command_stop = run.get("lift_command_stop_m", fixed["lift_command_stop_m"])
    state = "align"
    contact_time = last = previous_x = previous_bale_x = started = None
    previous_pitch, pitch_rate = None, 0.
    baseline_efforts, recent_loads, progress = deque(maxlen=10), deque(maxlen=10), deque()
    aligned, stopped = StableWindow(1.), StableWindow(1.)
    angle_sum = 0.
    angle_count = 0
    speed_total = speed_count = 0
    current_speed = boom = tilt = 0.
    hold_start = press_baseline = None
    ground_valid = False
    tilt_hold = TiltHold(config["angle_hold"]) if run.get("tilt_hold") == "active" else None
    deadline = time.monotonic() + 480
    report.update(n_reoperations=0, reached_shallow=False, max_bale_disp_m=0.)
    while True:
        states, poses, now, received = telemetry.snapshot()
        if server.poll() is not None or time.monotonic() - received > 4 or time.monotonic() > deadline:
            raise RuntimeError("Gazebo stopped or telemetry timed out")
        if now == last or any(abs(states[key][0] - now) > .001 for key in ("ground", "material")):
            time.sleep(.001)
            continue
        carrier, bale, tractor = (poses[key] for key in ("attachment_carrier", "bale_1", "simple_tractor"))
        x = tractor[0]
        dt = now - last if last is not None else 0.
        forward_speed = (x - previous_x) / dt if dt > 0 else 0.
        speed = abs(forward_speed)
        bale_speed = (bale[0] - previous_bale_x) / dt if dt > 0 else 0.
        previous_bale_x = bale[0]
        previous_x, last = x, now
        if started is None:
            started = now
        tip = transform(carrier, [attachment["root_x"] + attachment["spear_length"],
                                  0., attachment["root_z"]])
        axis = rotate(carrier[3:], [1., 0., 0.])
        actual_angle = math.atan2(axis[2], math.hypot(axis[0], axis[1]))
        tractor_axis = rotate(tractor[3:], [1., 0., 0.])
        tractor_pitch = math.atan2(tractor_axis[2], math.hypot(*tractor_axis[:2]))
        if previous_pitch is not None and dt > 0.:
            time_constant = config.get("angle_hold", {}).get("pitch_rate_filter_s", .12)
            pitch_rate += ((tractor_pitch - previous_pitch) / dt - pitch_rate) * dt / (time_constant + dt)
        previous_pitch = tractor_pitch
        sample = engagement(model, carrier, bale)
        depth = sample["depth_m"]
        attitude = bale_attitude(model, bale)
        bottom = attitude["bottom_height_m"]
        ground = states["ground"][1]
        q, qdot, _, effort, pressure = states["lift"][:5]
        tilt_effort = states["tilt"][3]
        tilt_q, tilt_qdot = states["tilt"][:2]
        estimated_angle = tractor_pitch + q + tilt_q + mount_pitch
        material = states["material"]
        if not all(math.isfinite(value) for value in (now, depth, ground, q, effort, pressure, *tractor, *bale)):
            raise RuntimeError("Non-finite state")
        if state == "align":
            if abs(ground - weight) < .20 * weight:
                ground_valid = True
            report["precontact_ground_normal_n"] = ground
            if aligned.update(now, abs(tip[2] - height) < .006 and abs(actual_angle - angle) < .008):
                if not ground_valid:
                    raise RuntimeError(f"Ground wrench did not reproduce bale weight: {ground:.1f} N vs {weight:.1f} N")
                state = "approach"
            elif now - started > 35.:
                return "align_fail", "Initial alignment did not converge"
        if state == "approach" and material[2] > 0.:
            contact_time, contact_x, initial_bale_x = now, x, bale[0]
            unloaded = baseline_efforts or [(effort, tilt_effort)]
            effort_baseline, tilt_baseline = [sum(xs)/len(xs) for xs in zip(*unloaded)]
            report["contact_time_sim_s"] = now
            state = "insert"
        elif state == "approach":
            baseline_efforts.append((effort, tilt_effort))
            if now - started > 60.:
                return "sim_error", "Vehicle did not reach first material contact"

        if contact_time is not None:
            t = now - contact_time
            push, advance = bale[0] - initial_bale_x, x - contact_x
            truth = ground - weight
            # Estimate vertical increment from equivalent joint torque and horizontal lever.
            lever = boom_jacobian(dx, dz, q, 0.) + (attachment["root_x"] +
                    attachment["spear_length"] - target / 2) * axis[0] - attachment["root_z"] * axis[2]
            cylinder = (effort_baseline - effort) / lever
            load_point = rotate(carrier[3:], [attachment["root_x"] +
                                attachment["spear_length"] - target / 2, 0., attachment["root_z"]])
            lx = load_point[0] + boom_jacobian(dx, dz, q, 0.)
            lz = load_point[2] + dx*math.sin(q) + dz*math.cos(q)
            tx, _, tz = load_point
            det = lx*tz - tx*lz
            d_lift, d_tilt = effort_baseline-effort, tilt_baseline-tilt_effort
            two_vertical = (d_lift*tz-d_tilt*lz)/det if abs(det) > .001 else math.nan
            two_axial = (lx*d_tilt-tx*d_lift)/det if abs(det) > .001 else math.nan
            if state == "insert":
                speed_total += forward_speed
                speed_count += 1
                report["actual_speed_mean"] = speed_total/speed_count
                report["actual_speed_min"] = min(report.get("actual_speed_min", forward_speed), forward_speed)
            recent_loads.append(truth)
            mean_load = sum(recent_loads) / len(recent_loads)
            degrees = math.degrees(actual_angle)
            angle_sum += degrees
            angle_count += 1
            progress.append((t, advance, depth))
            while len(progress) > 1 and progress[1][0] <= t - 5.:
                progress.popleft()
            if t > 5. and advance - progress[0][1] >= .05 and depth - progress[0][2] < .01:
                report["last_stall_s"] = t
            writer.writerow(dict(zip(FIELDS, (round(t, 6), advance, push, depth, degrees,
                math.degrees(q), -material[SIGNED_AXIAL], truth, cylinder, ground, effort, pressure,
                boom, tilt, current_speed, bottom, state, material[CUTTING],
                material[SIGNED_AXIAL] - material[CUTTING], material[WALL_NORMAL], material[2],
                forward_speed, bale_speed, states["ground"][2] if len(states["ground"]) > 2 else math.nan,
                material[3], material[5], tilt_effort, two_vertical, two_axial,
                math.degrees(tractor_pitch), math.degrees(estimated_angle), math.degrees(tilt_q)))))
            report.update(final_depth_m=depth, vehicle_advance_m=advance,
                          max_bale_disp_m=max(report["max_bale_disp_m"], push),
                          max_depth_m=max(report.get("max_depth_m", depth), depth),
                          peak_fn_ground_truth_n=max(report.get("peak_fn_ground_truth_n", truth), truth),
                          peak_fn_cylinder_n=max(report.get("peak_fn_cylinder_n", cylinder), cylinder),
                          spear_angle_mean_deg=angle_sum / angle_count,
                          spear_angle_max_dev_deg=max(report.get("spear_angle_max_dev_deg", 0.),
                                                      abs(degrees - math.degrees(angle))))
            if run["policy"] == "B" and depth >= run.get("shallow_depth_m", fixed["shallow_depth_m"]):
                report["reached_shallow"] = True
            if push > fixed["push_limit_m"]:
                return "push_limit", "Bale exceeded allowed forward displacement"
            lifting = state in ("lift", "hold")
            if attitude["tilt_deg"] > (20. if lifting else 10.) or (not lifting and bottom > .08):
                if lifting:
                    return "tip_lift", "Bale tilted past 20 deg during lift or hold"
                return "tip_insert", "Bale tilt or lift-off before lifting"
            if lifting and (sample["min_overlap_m"] < .25 or (state == "hold" and bottom < .20)):
                return "drop_after_lift", "Payload lost engagement or clearance"
            if state == "hold" and t - hold_start >= fixed["hold_s"]:
                report["time_to_success_s"] = t
                return "success", "Insertion and lift hold passed"
            if t >= fixed["budget_s"]:
                if run["policy"] == "B" and not report["reached_shallow"]:
                    return "no_shallow", "Time expired below shallow depth"
                stalled = state == "insert" and t - report.get("last_stall_s", -10.) < .10
                return ("stalled" if stalled else "timeout"), "First-contact time budget expired"
            if state == "insert":
                if run["policy"] == "B" and press_baseline is None and report["reached_shallow"]:
                    state = "brake_shallow"
                elif depth >= required_depth:
                    report["depth_before_lift_m"] = depth
                    state = "brake_lift"
                    stopped = StableWindow(1.)
            elif state == "brake_shallow" and stopped.update(now, speed < .01 and current_speed < .005):
                press_baseline = mean_load
                report["press_before_n"] = press_baseline
                report["press_start_depth_m"] = depth
                report["n_reoperations"] = 1
                state = "press"
            elif state == "press":
                if mean_load - press_baseline >= run.get("added_load_n", fixed["added_load_n"]):
                    report.update(press_threshold_n=mean_load, press_increment_n=mean_load - press_baseline)
                    neutral_until = now + 1.
                    state = "neutral"
                elif q <= lower + .0001 or pressure >= pressure_limit - .01:
                    return "downforce_limit", "Lift joint or hydraulic pressure limit during pressing"
            elif state == "neutral" and now >= neutral_until:
                report["press_after_neutral_n"] = mean_load
                state = "insert"
            elif state == "brake_lift" and stopped.update(now, speed < .01 and current_speed < .005):
                if depth < required_depth:
                    state = "insert"
                else:
                    state = "lift"
            elif state == "lift" and bottom >= lift_command_stop:
                state, hold_start = "hold", t

        requested = 0.
        boom = tilt = 0.
        if state == "align":
            jacobian = boom_jacobian(dx, dz, q, 0.)
            goal = clip(q + (height - tip[2]) / jacobian, 1.44)
            boom = clip(4. * (max(0., goal) - q) - qdot, .35)
            tilt = clip(tilt_tracking_command(angle - actual_angle, states["tilt"][1], qdot,
                                              45. * model["hydraulics"]["speed_scale"]), .25)
            if .0006 < abs(boom) < .06:
                boom = math.copysign(.06, boom)
            if .001 < abs(tilt) < .06:
                tilt = math.copysign(.06, tilt)
        elif state in ("approach", "insert"):
            endpoint = target + (.015 if resistance else 0.)
            if state == "insert" and run["policy"] == "B" and press_baseline is None:
                endpoint = run.get("shallow_depth_m", fixed["shallow_depth_m"]) + .015
            if extended:
                requested = (maximum if state == "approach" else
                             min(maximum, math.sqrt(2 * max(0., endpoint - depth))))
            else:
                requested = approach_speed(endpoint - depth, maximum)
            if state == "insert" and tilt_hold is not None:
                tilt = tilt_hold.update(now, estimated_angle, qdot + tilt_qdot + pitch_rate)
        elif state == "press":
            boom = -.06
        elif state == "lift":
            boom = .10
        if state == "press" and boom < 0:
            report["pressed"] = True
        ramp = (1. if extended and requested < current_speed else
                .5 if state == "brake_shallow" else .15)
        current_speed += clip(requested - current_speed, ramp * dt)
        command(current_speed, boom, tilt)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    parser.add_argument("trial", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    config = yaml.safe_load(args.config.read_text())
    run = json.loads(args.trial.read_text())
    report = dict(run)
    start = time.monotonic()
    trace = args.output / "timeseries.csv"
    with trace.open("w", newline="", buffering=1) as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS, lineterminator="\n")
        writer.writeheader()
        try:
            outcome, reason = measure(config, run, args.output, writer, report)
        except Exception as exc:
            outcome, reason = "sim_error", f"{type(exc).__name__}: {exc}"
    report.update(outcome=outcome, reason=reason, wall_time_s=time.monotonic() - start)
    (args.output / "result.json").write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()
