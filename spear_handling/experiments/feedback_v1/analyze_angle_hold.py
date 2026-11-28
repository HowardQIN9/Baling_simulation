"""Summarize paired pickups, pitch exposure, angle error, and tilt valve commands."""
import csv
from collections import Counter, defaultdict
import json
from statistics import median

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml

from analyze import read, series
from batch import RESULTS
from run_angle_hold import OUTPUT, trials


def write(path, rows):
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def metrics(path, row):
    trace = read(path)
    selected = np.array([s["state"] == "insert" for s in trace], dtype=bool)
    samples = [s for s, keep in zip(trace, selected) if keep]
    if not samples:
        return {}
    error, estimate, pitch, valve, torque = (
        series(samples, key) for key in ("spear_angle_deg", "estimated_spear_angle_deg",
                                         "tractor_pitch_deg", "tilt_valve", "tilt_effort_nm")
    )
    t_delta = np.diff(series(trace, "time_s"))
    weights = np.r_[t_delta, np.median(t_delta) if len(t_delta) else .02][selected]
    rms = lambda x: float(np.sqrt(np.average(x*x, weights=weights)))
    requested = int(row["pitch_disturbance_deg"])
    return dict(
        samples=len(samples), insertion_s=float(weights.sum()),
        angle_rmse_deg=rms(error), angle_bias_deg=float(np.average(error, weights=weights)),
        angle_p95_abs_deg=float(np.percentile(abs(error),95)), angle_peak_abs_deg=float(max(abs(error))),
        estimate_rmse_deg=rms(estimate-error), pitch_min_deg=float(min(pitch)),
        pitch_max_deg=float(max(pitch)), pitch_directional_peak_deg=float(
            max(requested*pitch) if requested else max(abs(pitch))),
        pitch_target_exposure_percent=float(
            100*np.average(requested*pitch>=.8,weights=weights) if requested else 0.),
        valve_mean_abs=float(np.average(abs(valve),weights=weights)),
        valve_peak_abs=float(max(abs(valve))), valve_integral_s=float(sum(abs(valve)*weights)),
        valve_duty_percent=float(100*np.average(abs(valve)>1e-8,weights=weights)),
        valve_saturation_percent=float(100*np.average(abs(valve)>=.12-1e-8,weights=weights)),
        tilt_peak_abs_nm=float(max(abs(torque))),
    )


def plot(output, aggregate):
    fig, axes = plt.subplots(1, 3, figsize=(11, 4.2), layout="constrained")
    groups = [(-1,.2),(-1,1.2),(0,.2),(0,1.2),(1,.2),(1,1.2)]
    for i, metric in enumerate(("successes", "median_trial_angle_rmse_deg", "median_trial_valve_mean_abs")):
        ax = axes[i]
        for offset, mode in ((-.17,"neutral"),(.17,"active")):
            data = {(r["pitch_deg"],r["speed_m_s"]):r[metric] for r in aggregate if r["mode"]==mode}
            ax.bar(np.arange(len(groups))+offset,[data[x] for x in groups],.32,label=mode.capitalize())
        ax.set(xticks=range(len(groups)),xticklabels=[f"{p:+}°\n{v:.1f}" for p,v in groups],
               xlabel="Terrain pitch target and speed cap (m/s)")
        ax.grid(axis="y",alpha=.2)
    axes[0].set_ylabel("Pickups out of 25")
    axes[1].set_ylabel("Median trial angle RMSE (°)")
    axes[2].set_ylabel("Median trial mean |valve fraction|")
    axes[0].legend()
    fig.savefig(RESULTS/"figures/angle_hold_summary.png",dpi=160)
    plt.close(fig)


def plot_center(output):
    fig, axes = plt.subplots(3, 3, sharex="col", figsize=(11, 7), layout="constrained")
    for col, pitch in enumerate((-1, 0, 1)):
        options = [
            [output/"timeseries"/f"ah_mu0.25_fc165_v1.20_p{pitch:+d}_{mode}_k{i}.csv"
             for mode in ("neutral", "active")] for i in (2, 1, 3, 4, 5)
        ]
        candidates = ([read(path) if path.exists() else [] for path in pair] for pair in options)
        traces = next((pair for pair in candidates if all(pair)), [])
        for trace, mode in zip(traces, ("Neutral", "Active")):
            insertion = [s for s in trace if s["state"] == "insert"]
            for ax, key, label in zip(
                axes[:, col], ("tractor_pitch_deg", "spear_angle_deg", "tilt_valve"),
                ("Tractor pitch (°)", "Measured tine angle (°)", "Tilt valve fraction"),
            ):
                ax.plot(series(insertion,"time_s"),series(insertion,key),label=mode)
                ax.set_ylabel(label)
                ax.grid(alpha=.25)
        axes[0,col].set_title(f"Center cell · {pitch:+d}° terrain")
        axes[2,col].set_xlabel("Time from contact (s)")
    if axes[0,0].lines:
        axes[0,0].legend()
    fig.savefig(RESULTS/"figures/angle_hold_center_traces.png",dpi=150)
    plt.close(fig)


def main(output=OUTPUT):
    config=yaml.safe_load((RESULTS/"config.yaml").read_text())
    rows=read(output/"runs.csv")
    expected={r["run_id"]:r for r in trials(config,"")}
    if len(rows)!=len(expected) or {r["run_id"] for r in rows}!=expected.keys():
        raise ValueError(f"Expected {len(expected)} complete unique records, got {len(rows)}")
    traces={}
    for r in rows:
        ident=r["run_id"]
        for field in ("seed","pert_height_m","pert_angle_deg","pert_lateral_m","cutting_v0_mm_s"):
            assert float(r[field])==float(expected[ident][field]), (ident,field)
        path=output/"timeseries"/(ident+".csv")
        traces[ident]=metrics(path,r) if path.exists() else {}
    keys=list(next(m for m in traces.values() if m))
    write(output/"trial_metrics.csv",[
        dict(run_id=r["run_id"],mode=r["tilt_hold"],pitch_deg=r["pitch_disturbance_deg"],
             speed_m_s=r["max_speed_cmd"], mu_g=r["mu_g"], cut_n_per_tine=r["f_cut_per_tine"],
             outcome=r["outcome"],**{k:traces[r["run_id"]].get(k) for k in keys}) for r in rows])
    cells=defaultdict(list)
    cohorts=defaultdict(list)
    for r in rows:
        prefix=(int(r["pitch_disturbance_deg"]),float(r["max_speed_cmd"]))
        cells[(*prefix,float(r["mu_g"]),int(r["f_cut_per_tine"]))].append(r)
        cohorts[prefix].append(r)

    def summarize(groups):
        out=[]
        for key, group in sorted(groups.items()):
            fields=("pitch_deg","speed_m_s","mu_g","cut_n_per_tine")[:len(key)]
            pair_outcome=Counter()
            pairs=defaultdict(dict)
            for r in group:
                pairs[(r["mu_g"],r["f_cut_per_tine"],r["seed"])][r["tilt_hold"]]=r
            paired_delta=[]
            for pair in pairs.values():
                na, ac = (pair[mode] for mode in ("neutral", "active"))
                outcomes=(na["outcome"], ac["outcome"])
                ok=tuple(x=="success" for x in outcomes)
                pair_outcome["error" if "sim_error" in outcomes else ok]+=1
                n, a = (traces[x["run_id"]] for x in (na, ac))
                if n and a:
                    paired_delta.append(a["angle_rmse_deg"]-n["angle_rmse_deg"])
            for mode in ("neutral","active"):
                runs=[r for r in group if r["tilt_hold"]==mode]
                measured=[traces[r["run_id"]] for r in runs if traces[r["run_id"]]]
                out.append(dict(zip(fields,key),mode=mode,n=len(runs),
                                successes=sum(r["outcome"]=="success" for r in runs),
                                sim_errors=sum(r["outcome"]=="sim_error" for r in runs),
                                neutral_only=pair_outcome[(True,False)],active_only=pair_outcome[(False,True)],
                                pairs_both_success=pair_outcome[(True,True)],
                                pairs_both_fail=pair_outcome[(False,False)],
                                pairs_with_sim_error=pair_outcome["error"], measured=len(measured),
                                paired_angle_rmse_delta_deg=median(paired_delta) if paired_delta else None,
                                **{"median_trial_"+k:median(m[k] for m in measured) if measured else None
                                   for k in keys}))
        return out

    cell=summarize(cells)
    aggregate=summarize(cohorts)
    write(output/"cells.csv",cell)
    write(output/"cohorts.csv",aggregate)
    plot(output,aggregate)
    plot_center(output)
    summary=dict(aggregate=aggregate,outcomes={mode:dict(Counter(r["outcome"] for r in rows
                 if r["tilt_hold"]==mode)) for mode in ("neutral","active")},
                 commits=sorted({r["git_commit"] for r in rows}),
                 errors=[(r["run_id"],r["reason"]) for r in rows if r["outcome"]=="sim_error"],
                 startup_retries=sum(int(r["startup_retries"] or 0) for r in rows))
    print(json.dumps(summary,indent=2))


if __name__ == "__main__":
    main()
