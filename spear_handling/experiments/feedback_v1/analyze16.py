"""Compare Phase 1.6 paired controls and isolated material diagnostics."""
from collections import Counter
import csv
import json
import math

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml

from analyze import read, series
from batch import RESULTS, phase16
from spikes import jumps, paired_trace


def write_table(path, rows):
    with path.open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def match(rows, mu, cut, speed, angle, factor=1.):
    return sorted([r for r in rows if (float(r["mu_g"]), float(r["f_cut_per_tine"]),
                 float(r["max_speed_cmd"]), float(r["entry_angle_cmd_deg"]),
                 float(r["transverse_stiffness_scale"])) == (mu, cut, speed, angle, factor)],
                 key=lambda r: int(r["seed"]))


def successful(row):
    return row["outcome"] == "success"


def compare_profiles(config, old, core):
    results = []
    for mu, cut in config["phase1_5"]["cells"]:
        prior = match(old, mu, cut, .20, 0)
        new = match(core, mu, cut, .20, 0)
        assert len(prior) == len(new) == 5
        for a, b in zip(prior, new):
            assert all(float(a[field]) == float(b[field]) for field in
                       ("seed", "pert_height_m", "pert_angle_deg", "pert_lateral_m"))
        results.append(dict(mu_g=mu, f_cut_per_tine=cut,
            legacy_success=sum(map(successful,prior)), extended_success=sum(map(successful,new)),
            switched_to_success=sum(not successful(a) and successful(b) for a,b in zip(prior,new)),
            switched_to_failure=sum(successful(a) and not successful(b) for a,b in zip(prior,new)),
            legacy_push=float(np.median([float(r["max_bale_disp_m"]) for r in prior])),
            extended_push=float(np.median([float(r["max_bale_disp_m"]) for r in new]))))
    return results


def angle_summary(config, core, earlier, trace):
    results = []
    mu, cut = config["phase1_5"]["center"]
    for speed in config["phase1_6"]["angle_speeds_m_s"]:
        for angle in config["phase1_6"]["tolerance_angles_deg"]:
            use = earlier if speed == 1.20 and angle == 0 else core
            runs = match(use, mu, cut, speed, angle)
            assert len(runs) == 5
            angles = [float(trace(r)[0]["spear_angle_deg"]) for r in runs if trace(r)]
            results.append(dict(speed=speed, nominal_angle_deg=angle, successes=sum(map(successful,runs)),
                entry_angle_min=min(angles, default=math.nan), entry_angle_max=max(angles, default=math.nan),
                entry_angle_median=float(np.median(angles)) if angles else math.nan,
                fail_codes="; ".join(f"{k}={v}" for k,v in Counter(r["outcome"] for r in runs).items())))
    return results


def stiffness_summary(config, trials, trace):
    out = []
    mu, cut = config["phase1_5"]["center"]
    for angle in config["phase1_6"]["stiffness_angles_deg"]:
        for factor in config["phase1_6"]["stiffness_factors"]:
            runs = match(trials, mu, cut, 1.20, angle, factor)
            assert len(runs) == 5
            wall, peak, friction, ground = [], [], [], []
            for run in runs:
                insertion=[r for r in trace(run) if r["state"] == "insert"]
                if insertion:
                    peak.append(max(series(insertion,"wall_normal_n")))
                band=[r for r in insertion if .05 <= float(r["depth_m"]) <= .15]
                if band:
                    for values,name in ((wall,"wall_normal_n"),(friction,"tine_friction_n"),
                                        (ground,"fn_ground_truth_n")):
                        values.append(np.median(series(band,name)))
            out.append(dict(angle_deg=angle, stiffness_factor=factor, successes=sum(map(successful,runs)),
                wall_median_n=float(np.median(wall)), wall_peak_median_n=float(np.median(peak)),
                tine_friction_median_n=float(np.median(friction)), ground_net_median_n=float(np.median(ground)),
                depth_band_runs=len(wall), outcomes=dict(Counter(r["outcome"] for r in runs))))
    return out


def cost_summary(config, baseline, earlier, trace):
    values=[]
    for v in config["phase1_5"]["speeds"]:
        for mu,cut in config["phase1_5"]["cells"]:
            group=match(baseline if v==.20 else earlier,mu,cut,v,0)
            assert len(group)==5
            for r in group:
                window=[]
                for sample in trace(r):
                    if sample["state"] in ("lift","hold"):
                        break
                    window.append(sample)
                if len(window)<3:
                    continue
                t=series(window,"time_s")
                dt=np.diff(t)
                midpoints=(t[:-1]+t[1:])/2
                actual={}
                for coord, name in (("vehicle_advance_m","tractor"),("bale_displacement_m","bale")):
                    velocity=np.diff(series(window,coord))/dt
                    actual[name]=np.diff(velocity)/np.diff(midpoints)
                values.append(dict(run_id=r["run_id"], speed=v, mu_g=mu, f_cut_per_tine=cut,
                    outcome=r["outcome"], peak_axial_n=float(max(-series(window,"axial_force_on_spear_n"))),
                    peak_tractor_deceleration_m_s2=max(0.,float(max(-actual["tractor"]))),
                    peak_bale_acceleration_m_s2=max(0.,float(max(actual["bale"]))),
                    peak_push_m=float(r["max_bale_disp_m"])))
    return values


def cutting_stats(steps, trace, controller):
    time=steps["time_s"]
    idx=np.clip(np.searchsorted(controller,time,side="right")-1,0,len(trace)-1)
    insert=(time>=controller[0])&(time<=controller[-1])&(
        np.array([r["state"] for r in trace])[idx]=="insert")
    sliding=insert&(steps["bale_vx_m_s"]>.03)&(steps["overlap_m"]>0.)
    windows=np.flatnonzero(insert)
    segments=np.split(windows,np.flatnonzero(np.diff(windows)>1)+1)
    return dict(jumps=sum(len(jumps(steps["axial_n"][span])) for span in segments),
        mean_cut_sliding_n=float(steps["cutting_n"][sliding].mean()) if sliding.any() else math.nan,
        mean_cut_insert_n=float(steps["cutting_n"][insert].mean()),
        sliding_steps=int(sliding.sum()), insert_steps=int(insert.sum()))


def chatter(output, config, trace):
    steps, rows, t=paired_trace(output,"A")
    baseline=cutting_stats(steps,rows,t)
    result=[dict(v0_mm_s=0,**baseline,delta_sliding_percent=0.,within_five_percent=True,
                 outcome="push_limit")]
    for scale in config["phase1_6"]["chatter_v0_mm_s"]:
        key=f"p16_cutting_v{scale}"
        folder=output/"force_traces"/key
        meta=json.loads((folder/"result.json").read_text())
        steps=np.genfromtxt(folder/"force_steps.csv.gz",delimiter=",",names=True)
        rows=trace(meta)
        stat=cutting_stats(steps,rows,meta["contact_time_sim_s"]+series(rows,"time_s"))
        change=stat["mean_cut_sliding_n"]/baseline["mean_cut_sliding_n"]-1.
        result.append(dict(v0_mm_s=scale,**stat,delta_sliding_percent=100*change,
                           within_five_percent=abs(change)<=config["phase1_6"]["chatter_mean_sliding_tolerance"],
                           outcome=meta["outcome"]))
    return result


def setup_plot(output, profiles, angles):
    figure,axes=plt.subplots(1,2,figsize=(11,4.4),layout="constrained")
    ax=axes[0]
    x=np.arange(len(profiles))
    for offset,key,label in ((-.16,"legacy_success","Original"),(.16,"extended_success","Extended")):
        ax.bar(x+offset,[row[key] for row in profiles],.30,label=label)
    ax.set(xticks=x,xticklabels=[f"{r['mu_g']:.2f} / {r['f_cut_per_tine']}" for r in profiles],
           xlabel="Ground friction / cutting (N/tine)",title="Same speed cap of 0.20 m/s")
    for speed in sorted({r["speed"] for r in angles}):
        rows=[r for r in angles if r["speed"]==speed]
        axes[1].plot([r["nominal_angle_deg"] for r in rows],[r["successes"] for r in rows],
                     "o-",label=f"{speed:.2f} m/s")
    axes[1].set(xticks=sorted({r["nominal_angle_deg"] for r in angles}),
                xlabel="Nominal angle offset (°)", title="Center cell, extended profile")
    for ax in axes:
        ax.set(ylabel="Successful pickups out of five",yticks=range(6),ylim=(0,5.4))
        ax.axhline(3,color="#555555",linestyle=":",linewidth=1)
        ax.legend()
        ax.grid(axis="y",alpha=.2)
    figure.savefig(output/"figures/phase1_6_profile_angle.png",dpi=160)
    plt.close(figure)


def main(output=RESULTS):
    cfg=yaml.safe_load((output/"config.yaml").read_text())
    runs=read(output/"runs.csv")
    baseline=[r for r in runs if r["phase"]=="1" and r["policy"]=="A"]
    earlier=[r for r in runs if r["phase"]=="1.5" and r["run_id"].startswith("p15_mu")]
    core=[r for r in runs if r["phase"]=="1.6" and r["run_id"].startswith(("p16_profile","p16_angle"))]
    stiffness=[r for r in runs if r["run_id"].startswith("p16_stiffness")]
    for actual, planned in ((core, phase16(cfg,"")), (stiffness,phase16(cfg,"",stiffness=True))):
        assert {r["run_id"] for r in actual}=={r["run_id"] for r in planned}
    from functools import lru_cache
    @lru_cache(maxsize=None)
    def read_trace(ident):
        return read(output/"timeseries"/(ident+".csv"))
    def trace(row):
        return read_trace(row["run_id"])
    profile=compare_profiles(cfg,baseline,core)
    angle=angle_summary(cfg,core,earlier,trace)
    stiff=stiffness_summary(cfg,stiffness,trace)
    cost=cost_summary(cfg,baseline,earlier,trace)
    cutting=chatter(output,cfg,trace)
    for name, data in (("profiles",profile),("angles",angle),("stiffness",stiff),
                       ("speed_cost",cost),("chatter",cutting)):
        write_table(output/"figures"/f"phase1_6_{name}.csv",data)
    setup_plot(output,profile,angle)
    print(json.dumps(dict(profile=profile,angle=angle,stiffness=stiff,chatter=cutting,
        core_outcomes=dict(Counter(r["outcome"] for r in core)),
        stiffness_outcomes=dict(Counter(r["outcome"] for r in stiffness))),
        indent=2))


if __name__ == "__main__":
    main()
