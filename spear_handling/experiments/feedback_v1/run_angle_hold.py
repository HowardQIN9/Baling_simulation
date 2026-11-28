"""Run the paired v1.1 angle-hold experiment."""
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import csv
import fcntl
import os
import subprocess

import yaml

from batch import COLUMNS, RESULTS, ROOT, run_worker


OUTPUT = RESULTS / "angle_hold"
FIELDS = (*COLUMNS, "tilt_hold", "pitch_disturbance_deg", "material_revision")


def trials(config, commit):
    plan = config["angle_hold"]
    for pitch in plan["pitch_levels_deg"]:
        for mu, cut in config["phase1_5"]["cells"]:
            for speed in plan["speeds_m_s"]:
                for i, (height, angle, lateral) in enumerate(config["grid"]["paired_perturbations"], 1):
                    for mode in ("neutral", "active"):
                        yield dict(
                            run_id=f"ah_mu{mu:.2f}_fc{cut}_v{speed:.2f}_p{pitch:+d}_{mode}_k{i}",
                            phase="angle_hold", policy="A", seed=config["grid"]["simulation_seed_base"] + i,
                            mu_g=mu, f_cut_per_tine=cut, bale_mass=config["model"]["bale"]["mass"],
                            pert_height_m=height, pert_angle_deg=angle, pert_lateral_m=lateral,
                            max_speed_cmd=speed, entry_angle_cmd_deg=0.,
                            tilt_hold=mode, pitch_disturbance_deg=pitch, drive_profile="extended",
                            cutting_v0_mm_s=5, lift_command_stop_m=config["fixed"]["lift_command_stop_m"],
                            transverse_stiffness_scale=1., git_commit=commit, material_revision="ab2b289",
                            contact_plugin=str(ROOT/"spear_handling/build/libSpearContact.so"),
                        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=max(1, len(os.sched_getaffinity(0))-2))
    parser.add_argument("--check", action="store_true", help="Run only the six center verification rows")
    args = parser.parse_args()
    config_path = RESULTS / "config.yaml"
    config = yaml.safe_load(config_path.read_text())
    commit = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    rows = list(trials(config, commit))
    if args.check:
        rows = [r for r in rows if (r["mu_g"], r["f_cut_per_tine"], r["max_speed_cmd"]) == (.25,165,1.20)
                and r["run_id"].endswith("_k2")]
    (OUTPUT/"timeseries").mkdir(parents=True, exist_ok=True)
    with (OUTPUT/"runs.csv").open("a+", newline="", buffering=1) as stream:
        fcntl.flock(stream, fcntl.LOCK_EX)
        stream.seek(0)
        completed = {r["run_id"] for r in csv.DictReader(stream)}
        writer = csv.DictWriter(stream, fieldnames=FIELDS, extrasaction="ignore", lineterminator="\n")
        if not stream.tell():
            writer.writeheader()
        with ThreadPoolExecutor(max_workers=args.workers) as workers:
            pending = {workers.submit(run_worker, row, OUTPUT, config_path,
                                      config["startup_retries"]): row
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
