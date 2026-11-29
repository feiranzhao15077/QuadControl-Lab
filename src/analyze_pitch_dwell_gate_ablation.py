"""Measure the added value of state-triggered arming on the retimed maneuver."""
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from analyze_pitch_return_throttle import measure
from pitch_double_reversal import write_table
from pitch_dwell_gate_ablation import ROOT, SPEC, casepath, digest, pitch, read, write
from pitch_joint_dwell_turn import samples


def load_case(path, speed, dt, policy):
    controller = read(path/"controller_plan.json")
    start, stop = controller["return_throttle"]["eligible_s"]
    row, ticks = measure(path,speed,dt,policy,{"law":controller["return_throttle"]})
    row["policy"] = row.pop("kind")
    row["armed_s"] = row.pop("trigger_s")
    state = samples(path)
    initial = state[0,1:4]
    before = state[state[:,0] <= start+1e-10]
    row["pre_window_3d_peak_m"] = np.linalg.norm(before[:,1:4]-initial,axis=1).max()
    row["pre_window_min_x_m"] = before[:,1].min()
    row["x_at_full_peak_m"] = state[round(row["full_peak_s"]/dt),1]
    row["failed_gates"] = "|".join(k[5:] for k,v in row.items() if k.startswith("gate_") and not v)
    # Audit the shared magnitude formula separately from the arming rule.
    law = controller["return_throttle"]
    armed = None
    logs = read(path/"controls.json")
    for tick in ticks:
        t = tick["time_s"]
        i = round(t/dt)
        sine = np.sin(state[i,19])
        base = tick["baseline_schedule_N"]
        desired_fx = tick["raw_Fx_N"]
        event = state[i,1]>0 and state[i,4]<=0 and sine<0 and tick["actual_Fx_N"]<desired_fx
        if armed is None and (policy == "continuous" or event):
            armed = t
        target = base
        if armed is not None and sine < 0:
            optimum = (desired_fx*sine + law["regularization"]*base)/(sine*sine + law["regularization"])
            w = 0.5*(1-np.cos(np.pi*min(t-armed, stop-t, law["transition_s"])/law["transition_s"]))
            target += w*(np.clip(optimum,law["floor_N"],base)-base)
        if abs(tick["target_N"]-target)>1e-10:
            raise ValueError(f"Wrong thrust allocation: {path.name} at {t}")
        if logs[round(t/controller["task"]["control_dt_s"])]["throttle_trigger_s"] != armed:
            raise ValueError(f"Unexpected arming time: {path.name}")
    return row, ticks, state


def compare(a, b, ta, tb, sa, sb, margin):
    n = min(len(ta),len(tb))
    times = np.array([r["time_s"] for r in ta[:n]])
    if not np.array_equal(times, [r["time_s"] for r in tb[:n]]):
        raise ValueError("Nonmatching control clocks")
    target_diff = np.array([rb["target_N"]-ra["target_N"] for ra,rb in zip(ta[:n],tb[:n])])
    changed = np.flatnonzero(target_diff != 0.)
    first = float(times[changed[0]]) if len(changed) else None
    count = min(len(sa),len(sb)) if first is None else round(first/a["dt_s"])+1
    if not np.array_equal(sa[:count],sb[:count]):
        raise ValueError("Flight states diverge before the return thrust commands differ")
    signed_extent = all(r["completed"] and r["post_turn_max_x_m"] is not None and r["post_turn_max_x_m"]>0
                        and r["subsequent_min_x_m"] is not None and r["subsequent_min_x_m"]<0 for r in (a,b))
    def delta(key):
        return None if a[key] is None or b[key] is None else b[key]-a[key]
    forward = delta("post_turn_max_x_m")
    rear_signed = delta("subsequent_min_x_m")
    rear = -rear_signed if signed_extent else None
    full = delta("full_peak_m")
    lost = [k[5:] for k,v in a.items() if k.startswith("gate_") and v and not b[k]]
    if not signed_extent:
        verdict = "no_comparable_peak_pair"
    elif rear < -margin and forward <= margin and full <= margin and not lost:
        verdict = "supports_gate"
    elif max(abs(forward),abs(rear),abs(full)) <= margin and not lost:
        verdict = "similar"
    else:
        verdict = "no_gate_advantage_by_criterion"
    nstate = min(len(sa),len(sb))
    return dict(speed=a["speed"],dt_s=a["dt_s"], continuous_armed_s=a["armed_s"],gated_armed_s=b["armed_s"],
                continuous_first_cut_s=a["first_thrust_cut_s"],gated_first_cut_s=b["first_thrust_cut_s"],
                first_distinct_target_s=first,identical_states_through_s=sa[count-1,0],
                delta_forward_m=forward,delta_rear_magnitude_m=rear,delta_full_peak_m=full,
                max_abs_paired_x_difference_m=np.max(abs(sb[:nstate,1]-sa[:nstate,1])),
                delta_peak_power_W=delta("peak_power_W"),delta_energy_J=delta("electrical_energy_J"),
                lost_original_gates="|".join(lost),verdict=verdict)


def plot(out, spec, coarse, paths, ticks, rows):
    fig, axes = plt.subplots(3,2,figsize=(11,8.8),layout="constrained")
    by_case = {(r["policy"],r["speed"]):r for r in rows if r["dt_s"]==coarse}
    for col,(speed,title) in enumerate(zip(spec["speeds"],("名义舵机","舵机慢 15%"),strict=True)):
        pos, thrust, difference = axes[:,col]
        states = {}
        for policy,label,color,style in (("continuous","窗口内持续调节","#A4521A","--"),
                                         ("gated","识别回程后调节","#006FA6","-")):
            p = paths[policy,speed]
            s = samples(p)
            states[policy] = s
            pos.plot(s[:,0],100*s[:,1],label=label,color=color,ls=style,lw=1.75)
            hist = [r for r in ticks if r["kind"]==policy and r["speed"]==speed and r["dt_s"]==coarse]
            thrust.step([r["time_s"] for r in hist],[r["target_N"] for r in hist],where="post",
                        label=label,color=color,ls=style,lw=1.6)
        law = read(paths["gated",speed]/"controller_plan.json")["return_throttle"]
        start,end = law["eligible_s"]
        pos.axvspan(start,end,color="#519780",alpha=.10,lw=0)
        for y in (-20,20):
            pos.axhline(y,c="#555",lw=.85,ls=":")
        at = by_case["gated",speed]["armed_s"]
        if at is not None:
            thrust.axvline(at, c="#006FA6", lw=1,ls=":",label="检测到回程")
        pos.set(title=title, ylabel="前后位置（cm）", xlim=(0,12.3))
        thrust.set(title=f"{title}的回程推力指令",ylabel="尾桨总推力指令（N）",xlim=(start,end))
        thrust.legend(frameon=False,fontsize=8)
        n = min(map(len, states.values()))
        t = states["gated"][:n,0]
        dx = states["gated"][:n,1] - states["continuous"][:n,1]
        difference.plot(t, 1000*dx, c="#305C87", lw=1.65)
        difference.axhline(0, c="#555", lw=.8, ls=":")
        difference.axvspan(start,end,color="#519780",alpha=.10,lw=0)
        difference.set(title="配对轨迹的位置差",ylabel="触发减持续（mm，向前为正）",
                       xlim=(start,min(t[-1],end+1)))
    axes[0,0].legend(frameon=False,fontsize=9)
    for ax in axes.flat:
        ax.set_xlabel("仿真时间（s）")
        ax.grid(axis="y",alpha=.15)
        ax.spines[["top","right"]].set_visible(False)
    fig.suptitle("两次换向间停留 0.80 s · 回程触发条件对照 · 1 ms 实算轨迹")
    fig.savefig(ROOT/"figures"/(out.name+".png"),dpi=175)
    plt.close(fig)


def main():
    spec = read(SPEC)
    out = ROOT/"runs"/spec["study_id"]
    manifest = read(out/"manifest.json")
    if manifest["status"] not in ("integrations_finished","completed") or read(out/"plan.json")["experiment"] != spec:
        raise ValueError("Incomplete or different protocol")
    rows, history, comparisons, refinements, verdicts, paths = [], [], [], {}, {}, {}
    for speed in spec["speeds"]:
        speed_verdicts = []
        for dt in spec["steps_s"]:
            data = {}
            cases = {policy:casepath(out/f"{policy}_{speed}",dt) for policy in spec["policies"]}
            for f in ("case_plan.json","controller_plan.json","vehicle.json"):
                if digest(cases["continuous"]/f) != digest(cases["gated"]/f):
                    raise ValueError(f"Different paired configuration: {f}")
            for policy,path in cases.items():
                data[policy] = load_case(path,speed,dt,policy)
                row, ticks, _ = data[policy]
                rows.append(row)
                history.extend(ticks)
                if dt == spec["steps_s"][0]:
                    paths[policy,speed] = path
            a,ta,sa=data["continuous"]
            b,tb,sb=data["gated"]
            pair=compare(a,b,ta,tb,sa,sb,spec["practical_margin_m"])
            comparisons.append(pair)
            speed_verdicts.append(pair["verdict"])
        stable=True
        for policy in spec["policies"]:
            label=f"{policy}_{speed}"
            full,half=[casepath(out/label,dt) for dt in spec["steps_s"]]
            check=pitch.compare_steps(read(full/"case_plan.json"),full,half)
            check["same_gates"]=read(full/"summary.json")["checks"]==read(half/"summary.json")["checks"]
            refinements[label]=check
            stable=stable and check["passed"] and check["same_gates"]
        verdicts[speed]=speed_verdicts[0] if stable and len(set(speed_verdicts))==1 else "inconsistent_refinement"
    write_table(out/"comparison.csv",rows)
    write_table(out/"paired_effects.csv",comparisons)
    write_table(out/"return_ticks.csv",history)
    write(out/"refinement.json",refinements)
    with plt.rc_context({"font.sans-serif":["Microsoft YaHei","SimHei","DejaVu Sans"],"axes.unicode_minus":False}):
        plot(out,spec,spec["steps_s"][0],paths,history,rows)
    manifest.update(status="completed",verdict_by_speed=verdicts,
                    refinement_consistent=all(r["passed"] and r["same_gates"] for r in refinements.values()),
                    analysis_sha256=digest(Path(__file__)))
    write(out/"manifest.json",manifest)


if __name__=="__main__":
    main()
