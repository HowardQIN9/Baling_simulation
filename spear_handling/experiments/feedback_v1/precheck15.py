"""Create Phase 1.5 preregistered predictions and inspect the historical drive traces."""
import csv
import math
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml

from analyze import read, series
from batch import RESULTS, phase15_settings


def predict(output=RESULTS):
    config = yaml.safe_load((output / "config.yaml").read_text())
    resistance = {int(r["f_cut_per_tine_n"]): float(r["total_r_n"])
                  for r in read(output / "figures" / "prediction_lines.csv")}
    mass = config["model"]["bale"]["mass"]
    depth = config["fixed"]["target_depth_m"]
    push = config["fixed"]["push_limit_m"]
    with (output / "figures" / "phase1_5_predictions.csv").open("w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(("sweep", "mu_g", "cut_n_per_tine", "cap_m_s", "angle_deg", "r_n",
                    "axial_ground_change_n", "ground_hold_change_n", "wall_load_change_n",
                    "assumed_tine_friction_change_n", "accel_m_s2", "max_depth_before_push_m",
                    "push_when_target_reached_m", "predict_reach_depth"))
        for sweep, points in phase15_settings(config).items():
            for mu, cut, speed, angle in points:
                r = resistance[cut]
                pitch = math.radians(angle)
                ground_change = -r * math.sin(pitch)
                # The history-dependent wall response cannot be assigned a signed value in advance.
                acceleration = max(0., (r * math.cos(pitch) - mu * (mass*9.8 + ground_change)) / mass)
                if acceleration:
                    t = min(speed / acceleration, math.sqrt(2 * push / acceleration))
                    max_depth = speed*t - acceleration*t*t/2
                else:
                    max_depth = math.inf
                reaches = max_depth >= depth
                if reaches:
                    # Stable root of v*t - a*t^2/2 = depth.
                    reach_time = 2*depth / (speed + math.sqrt(max(0., speed*speed - 2*acceleration*depth)))
                    required_push = acceleration*reach_time**2/2
                else:
                    required_push = math.nan
                w.writerow((sweep, mu, cut, speed, angle, f"{r:.6f}", f"{ground_change:.6f}",
                            f"{mu*ground_change:.6f}", "unmeasured", 0,
                            f"{acceleration:.6f}", f"{max_depth:.6f}", f"{required_push:.6f}", reaches))


def historical_drive(output=RESULTS):
    records = [r for r in read(output / "runs.csv") if r["phase"] == "1" and r["policy"] == "A"]
    fig, ax = plt.subplots(figsize=(9, 4.5), layout="constrained")
    peaks, plateau, high_load, loaded_peaks = [], [], [], []
    for record in records:
        rows = read(output / "timeseries" / (record["run_id"] + ".csv"))
        if len(rows) < 2:
            continue
        time = series(rows, "time_s")
        speed = np.diff(series(rows, "vehicle_advance_m")) / np.diff(time)
        command = series(rows, "drive_command_m_s")[1:]
        axial = -series(rows, "axial_force_on_spear_n")[1:]
        ax.plot(time[1:], speed, color="#497a9a", alpha=.12)
        plateau.extend((speed-command)[command >= .195])
        high_load.extend((speed-command)[(command >= .195) & (axial >= 500)])
        loaded_peaks.extend(axial[(command >= .195) & (np.abs(speed-command)<.01)])
        peaks.append(max(axial))
    ax.axhline(.20, color="black", linestyle="--", label="0.20 m/s command cap")
    ax.set(xlabel="Time from first material contact (s)", ylabel="Measured tractor forward speed (m/s)")
    ax.legend()
    fig.savefig(output / "figures" / "phase1_5_drive.png", dpi=150)
    plt.close(fig)
    print("historical drive", len(peaks), "peak axial resistance", max(peaks),
          "peak while tracking cap", max(loaded_peaks),
          "cap tracking error p05/p50/p95", np.percentile(plateau, [5, 50, 95]),
          "under ≥500 N", np.percentile(high_load, [5, 50, 95]))


if __name__ == "__main__":
    predict()
    historical_drive()
