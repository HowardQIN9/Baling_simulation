"""Schedule reproducible insertion trials, one Gazebo partition per worker."""
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import csv
import gzip
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
import uuid

import yaml

from trial import ROOT


RESULTS = ROOT / "results" / "exp_feedback_v1"
COLUMNS = ("run_id", "phase", "policy", "seed", "mu_g", "f_cut_per_tine", "bale_mass",
           "pert_height_m", "pert_angle_deg", "pert_lateral_m", "outcome", "final_depth_m",
           "max_bale_disp_m", "vehicle_advance_m", "time_to_success_s", "reached_shallow",
           "peak_fn_ground_truth_n", "peak_fn_cylinder_n", "spear_angle_mean_deg",
           "spear_angle_max_dev_deg", "n_reoperations", "wall_time_s", "git_commit",
           "reason", "max_depth_m", "depth_before_lift_m", "press_before_n",
           "press_threshold_n", "press_increment_n", "press_after_neutral_n",
           "press_start_depth_m", "precontact_ground_normal_n", "lift_command_stop_m",
           "startup_retries", "startup_timeout_notes", "force_logging",
           "max_speed_cmd", "entry_angle_cmd_deg", "actual_speed_mean", "actual_speed_min",
           "pressed", "readiness_refreshes", "drive_profile", "transverse_stiffness_scale",
           "cutting_v0_mm_s")


def phase0(config, commit):
    phase = config["phase0"]
    shared = dict(phase=0, seed=phase["seed"], mu_g=phase["center_ground_mu"],
                  f_cut_per_tine=phase["center_cutting_per_tine_n"],
                  bale_mass=config["model"]["bale"]["mass"],
                  pert_height_m=0., pert_angle_deg=0., pert_lateral_m=0., git_commit=commit)
    return [
        *(dict(shared, run_id=f"p0_repeat_A_{i}", policy="A") for i in range(1, 6)),
        *(dict(shared, run_id=f"p0_center_{policy}", policy=policy) for policy in ("A", "B")),
        *(dict(shared, run_id=f"p0_resistance_{cut}", policy="A",
               mu_g=phase["resistance_ground_mu"], f_cut_per_tine=cut)
          for cut in phase["resistance_cutting_per_tine_n"]),
    ]


def phase1(config, commit):
    grid = config["grid"]
    for mu in grid["mu_g"]:
        for cutting in grid["f_cut_per_tine"]:
            for index, (height, angle, lateral) in enumerate(grid["paired_perturbations"], 1):
                for policy in ("A", "B"):
                    yield dict(
                        run_id=f"p1_mu{mu:.2f}_fc{cutting}_{policy}_k{index}",
                        phase=1, policy=policy, seed=grid["simulation_seed_base"] + index,
                        mu_g=mu, f_cut_per_tine=cutting, bale_mass=config["model"]["bale"]["mass"],
                        pert_height_m=height, pert_angle_deg=angle, pert_lateral_m=lateral,
                        git_commit=commit,
                    )


def phase15_settings(config):
    plan = config["phase1_5"]
    center = tuple(plan["center"])
    speed = [(mu, cut, v, 0) for mu, cut in plan["cells"] for v in plan["speeds"]]
    angle = [(mu, cut, .20, a) for mu, cut in plan["cells"] for a in plan["angles"]]
    cross = [(*center, v, a) for v in plan["center_speeds"] for a in plan["center_angles"]]
    return {"speed": speed, "angle": angle, "center": cross}


def phase15(config, commit):
    points = dict.fromkeys(point for points in phase15_settings(config).values() for point in points)
    for mu, cut, speed, angle in points:
        if speed == .20 and angle == 0:
            continue
        for k, (height, pitch, lateral) in enumerate(config["grid"]["paired_perturbations"], 1):
            yield dict(run_id=f"p15_mu{mu:.2f}_fc{cut}_v{speed:.2f}_a{angle:+d}_k{k}",
                       phase=1.5, policy="A", seed=config["grid"]["simulation_seed_base"] + k,
                       mu_g=mu, f_cut_per_tine=cut, bale_mass=config["model"]["bale"]["mass"],
                       pert_height_m=height, pert_angle_deg=pitch, pert_lateral_m=lateral,
                       max_speed_cmd=speed, entry_angle_cmd_deg=angle, git_commit=commit)


def phase16(config, commit, stiffness=False):
    plan = config["phase1_6"]
    center = tuple(config["phase1_5"]["center"])
    points = []
    if stiffness:
        points = [("stiffness", *center, 1.20, angle, factor)
                  for angle in plan["stiffness_angles_deg"] for factor in plan["stiffness_factors"]]
    else:
        points = [("profile", *cell, .20, 0., 1.) for cell in config["phase1_5"]["cells"]]
        points.extend(("angle", *center, speed, angle, 1.)
                      for speed in plan["angle_speeds_m_s"]
                      for angle in plan["tolerance_angles_deg"] if angle != 0.)
    for sweep, mu, cut, speed, angle, factor in points:
        for k, (height, pitch, lateral) in enumerate(config["grid"]["paired_perturbations"], 1):
            yield dict(run_id=f"p16_{sweep}_mu{mu:.2f}_fc{cut}_v{speed:.2f}_a{angle:+.1f}_s{factor:g}_k{k}",
                       phase=1.6, policy="A", seed=config["grid"]["simulation_seed_base"] + k,
                       mu_g=mu, f_cut_per_tine=cut, bale_mass=config["model"]["bale"]["mass"],
                       pert_height_m=height, pert_angle_deg=pitch, pert_lateral_m=lateral,
                       max_speed_cmd=speed, entry_angle_cmd_deg=angle, drive_profile="extended",
                       transverse_stiffness_scale=factor, git_commit=commit)


def a1_samples(config):
    """Paired per-sample draws: bale mass, ground friction and entry perturbation."""
    import random
    plan = config["a1"]
    rng = random.Random(plan["sample_seed"])
    low, mode, high = plan["mass_triangular_kg"]
    mu_low, mu_high = plan["mu_uniform"]
    sigma = config["grid"]["perturbation_sigma"]
    limit = config["grid"]["truncation_sigma"]

    def truncated(s):
        while True:
            value = rng.gauss(0., s)
            if abs(value) <= limit * s:
                return value

    return [dict(bale_mass=rng.triangular(low, high, mode), mu_g=rng.uniform(mu_low, mu_high),
                 pert_height_m=truncated(sigma[0]), pert_angle_deg=truncated(sigma[1]),
                 pert_lateral_m=truncated(sigma[2]))
            for _ in range(plan["samples"])]


def a1_level(config, level):
    """Per-tine resistance level: tip share plus confinement friction, linear in depth."""
    plan = config["a1"]
    target = plan["top_force_per_tine_n"] * level
    tip = plan["tip_share"] * target
    confinement = (1 - plan["tip_share"]) * target / (
        config["model"]["friction"]["bale_spear"] * plan["reference_depth_m"])
    return tip, confinement


def a1_rows(config, commit, experiment, level=None):
    plan = config["a1"]
    samples = a1_samples(config)
    if experiment == "height":
        for fraction in plan["height_fractions"]:
            tip, confinement = a1_level(config, level)
            for speed in plan["e1_speeds"]:
                for k, sample in enumerate(samples, 1):
                    yield dict(sample, run_id=f"a1h_L{level:g}_A_v{speed:.2f}_h{fraction:.2f}_k{k}",
                               phase="a1_height", policy="A",
                               seed=config["grid"]["simulation_seed_base"] + k,
                               f_cut_per_tine=tip, confinement_per_m=confinement,
                               max_speed_cmd=speed, entry_angle_cmd_deg=0., height_fraction=fraction,
                               drive_profile="extended", git_commit=commit)
        return
    if experiment == "depth":
        tip, confinement = a1_level(config, level)
        for depth in plan["target_depths_m"]:
            for speed in plan["e1_speeds"]:
                for k, sample in enumerate(samples, 1):
                    yield dict(sample, run_id=f"a1d_L{level:g}_A_v{speed:.2f}_d{depth:.2f}_k{k}",
                               phase="a1_depth", policy="A",
                               seed=config["grid"]["simulation_seed_base"] + k,
                               f_cut_per_tine=tip, confinement_per_m=confinement,
                               max_speed_cmd=speed, entry_angle_cmd_deg=0., target_depth_m=depth,
                               drive_profile="extended", git_commit=commit)
        return
    if experiment == "press":
        tip, confinement = a1_level(config, level)
        for load in plan["press_loads_n"]:
            for speed in plan["e1_speeds"]:
                for k, sample in enumerate(samples, 1):
                    yield dict(sample, run_id=f"a1p_L{level:g}_B_v{speed:.2f}_p{load / 1000:g}k_k{k}",
                               phase="a1_press", policy="B",
                               seed=config["grid"]["simulation_seed_base"] + k,
                               f_cut_per_tine=tip, confinement_per_m=confinement,
                               max_speed_cmd=speed, entry_angle_cmd_deg=0., added_load_n=float(load),
                               shallow_depth_m=plan["press_depth_m"],
                               drive_profile="extended", git_commit=commit)
        return
    if experiment == "e1":
        conditions = [(lv, "A", v, 0.) for lv in plan["levels"] for v in plan["e1_speeds"]]
    else:
        conditions = [(level, p, v, a) for p in plan["e2_policies"]
                      for v in plan["e2_speeds"] for a in plan["e2_angles"]]
    for lv, policy, speed, angle in conditions:
        tip, confinement = a1_level(config, lv)
        for k, sample in enumerate(samples, 1):
            yield dict(sample, run_id=f"a1{experiment}_L{lv:g}_{policy}_v{speed:.2f}_a{angle:+.0f}_k{k}",
                       phase=f"a1_{experiment}", policy=policy,
                       seed=config["grid"]["simulation_seed_base"] + k,
                       f_cut_per_tine=tip, confinement_per_m=confinement,
                       max_speed_cmd=speed, entry_angle_cmd_deg=angle,
                       drive_profile="extended", git_commit=commit)


def run_attempt(row, config_path):
    directory = ROOT / "runs" / "feedback_v1" / row["run_id"] / uuid.uuid4().hex[:8]
    directory.mkdir(parents=True)
    inputs = directory / "trial.json"
    inputs.write_text(json.dumps(row, indent=2) + "\n")
    env = dict(os.environ, GZ_PARTITION=f"feedback_v1_{directory.name}")
    start = time.monotonic()
    with (directory / "worker.log").open("w") as log:
        process = subprocess.run([sys.executable, "-B", str(Path(__file__).with_name("trial.py")),
                                  str(config_path), str(inputs), str(directory)],
                                 env=env, stdout=log, stderr=log)
    result = directory / "result.json"
    if result.exists() and process.returncode == 0:
        report = json.loads(result.read_text())
        if row["policy"] == "A":
            report.pop("reached_shallow", None)
    else:
        report = dict(row, outcome="sim_error", wall_time_s=time.monotonic() - start,
                      reason=f"Worker exited {process.returncode}. See {directory.relative_to(ROOT)}.")
    return report, directory


def run_worker(row, output, config_path, retry_limit):
    start = time.monotonic()
    timeouts = []
    for retries in range(retry_limit + 1):
        report, directory = run_attempt(row, config_path)
        if not report.get("startup_timeout"):
            break
        timeouts.append(f"{directory.name}: {report['reason']}")
    report.update(startup_retries=retries, startup_timeout_notes=" | ".join(timeouts),
                  wall_time_s=time.monotonic() - start)
    trace = directory / "timeseries.csv"
    if trace.exists():
        destination = output / "timeseries" / (row["run_id"] + ".csv")
        temporary = destination.with_suffix(".tmp")
        shutil.copyfile(trace, temporary)
        temporary.replace(destination)
    if row.get("force_logging"):
        force_dir = output / "force_traces" / row["run_id"]
        force_dir.mkdir(parents=True, exist_ok=True)
        for name in ("force_steps.csv", "contact_points.csv"):
            source = directory / name
            if source.exists():
                destination = force_dir / (name + ".gz")
                temporary = destination.with_suffix(".tmp")
                with source.open("rb") as raw, gzip.open(temporary, "wb") as compressed:
                    shutil.copyfileobj(raw, compressed)
                temporary.replace(destination)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=max(1, len(os.sched_getaffinity(0)) - 2))
    parser.add_argument("--output", type=Path, default=RESULTS)
    parser.add_argument("--run-id", action="append", help="Select specific run IDs")
    parser.add_argument("--diagnostics", action="store_true",
                        help="Repeat the failed A startup and check pickup clearance margin")
    parser.add_argument("--force-diagnostic", action="store_true",
                        help="Run only the Phase 0.5 force measurements")
    parser.add_argument("--prediction-calibration", action="store_true",
                        help="Measure the two extra high-friction resistance settings")
    parser.add_argument("--phase1", action="store_true", help="Run the paired Phase 1 grid")
    parser.add_argument("--phase1-5", action="store_true", help="Run Phase 1.5 speed and angle screens")
    parser.add_argument("--phase1-6", action="store_true", help="Run the profile and fine-angle screens")
    parser.add_argument("--phase1-6-stiffness", action="store_true", help="Run only the stiffness diagnostic")
    parser.add_argument("--a1-e1", action="store_true", help="A1 v2: insertion resistance level scan")
    parser.add_argument("--a1-e2-level", type=float, help="A1 v2: main speed x angle x policy study")
    parser.add_argument("--a1-height-level", type=float, help="A1 v2: insertion height study")
    parser.add_argument("--a1-press-level", type=float, help="A1 v2: policy B downforce study")
    parser.add_argument("--a1-depth-level", type=float, help="A1 v2: target insertion depth study")
    args = parser.parse_args()
    output = args.output.resolve()
    config_path = output / "config.yaml"
    config = yaml.safe_load(config_path.read_text())
    commit = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    rows = phase0(config, commit)
    if args.diagnostics:
        by_id = {row["run_id"]: row for row in rows}
        rows.extend([
            dict(by_id["p0_repeat_A_2"], run_id="p0_repeat_A_2_retry"),
            dict(by_id["p0_resistance_165"], run_id="p0_lift_check_165", lift_command_stop_m=.25),
            dict(by_id["p0_center_B"], run_id="p0_center_B_matched"),
        ])
    if args.force_diagnostic:
        rows = [
            dict(row, phase=0.5, force_logging=True, run_id=row["run_id"].replace("p0_", "p05_"))
            for row in rows
            if row["run_id"] in ("p0_center_A", "p0_center_B")
            or row["run_id"].startswith("p0_resistance")
        ]
    if args.prediction_calibration:
        prototype = next(row for row in rows if row["run_id"] == "p0_resistance_165")
        rows = [
            dict(prototype, phase=0.5, run_id=f"p05_resistance_{cut}", f_cut_per_tine=cut)
            for cut in config["grid"]["supplemental_resistance_cutting_n"]
        ]
    if args.phase1:
        prediction = output / "figures" / "prediction_lines.csv"
        if not prediction.is_file():
            parser.error("Commit the prediction lines before launching Phase 1")
        relative = prediction.relative_to(ROOT)
        if prediction.read_bytes() != subprocess.check_output(
            ["git", "show", f"{commit}:{relative}"], cwd=ROOT
        ):
            parser.error("The prediction lines must match the committed version")
        rows = list(phase1(config, commit))
    if args.phase1_5:
        prediction = output / "figures" / "phase1_5_predictions.csv"
        if not prediction.is_file() or prediction.read_bytes() != subprocess.check_output(
            ["git", "show", f"{commit}:{prediction.relative_to(ROOT)}"], cwd=ROOT
        ):
            parser.error("Commit Phase 1.5 predictions before launching the screens")
        rows = list(phase15(config, commit))
    if args.phase1_6 or args.phase1_6_stiffness:
        rows = list(phase16(config, commit, stiffness=args.phase1_6_stiffness))
    if args.a1_e1:
        rows = list(a1_rows(config, commit, "e1"))
    if args.a1_e2_level is not None:
        rows = list(a1_rows(config, commit, "e2", args.a1_e2_level))
    if args.a1_height_level is not None:
        rows = list(a1_rows(config, commit, "height", args.a1_height_level))
    if args.a1_press_level is not None:
        rows = list(a1_rows(config, commit, "press", args.a1_press_level))
    if args.a1_depth_level is not None:
        rows = list(a1_rows(config, commit, "depth", args.a1_depth_level))
    for row in rows:
        row.setdefault("lift_command_stop_m", config["fixed"]["lift_command_stop_m"])
    if args.run_id:
        unknown = set(args.run_id) - {row["run_id"] for row in rows}
        if unknown:
            parser.error(f"Unknown run IDs: {sorted(unknown)}")
        rows = [row for row in rows if row["run_id"] in args.run_id]
    (output / "timeseries").mkdir(exist_ok=True)
    table = output / "runs.csv"
    # Only one batch may append to an output directory at a time.
    import fcntl
    with table.open("a+", newline="", buffering=1) as stream:
        fcntl.flock(stream, fcntl.LOCK_EX)
        stream.seek(0)
        completed = {row["run_id"] for row in csv.DictReader(stream)}
        writer = csv.DictWriter(stream, fieldnames=COLUMNS, extrasaction="ignore", lineterminator="\n")
        if completed:
            stream.seek(0)
            if tuple(csv.DictReader(stream).fieldnames) != COLUMNS:
                raise ValueError("Existing runs.csv columns differ from the runner schema")
            stream.seek(0, os.SEEK_END)
        if stream.tell() == 0:
            writer.writeheader()
            stream.flush()
        with ThreadPoolExecutor(max_workers=args.workers) as workers:
            pending = {workers.submit(run_worker, row, output, config_path,
                                      config.get("startup_retries", 2)): row
                       for row in rows if row["run_id"] not in completed}
            for future in as_completed(pending):
                row = pending[future]
                try:
                    report = future.result()
                except Exception as exc:
                    report = dict(row, outcome="sim_error", reason=f"{type(exc).__name__}: {exc}")
                writer.writerow(report)
                stream.flush()
                os.fsync(stream.fileno())
                print(f'{row["run_id"]}: {report["outcome"]} ({report["reason"]})', flush=True)


if __name__ == "__main__":
    main()
