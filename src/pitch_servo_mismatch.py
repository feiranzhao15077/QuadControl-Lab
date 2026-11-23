"""Sensitivity of continuous pitch reversals to slower physical hinge speeds."""
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import redirect_stdout
from copy import deepcopy
import hashlib
import traceback
import zipfile

import matplotlib.pyplot as plt
import numpy as np

from analyze_stationary_pitch import trace
from pitch_double_reversal import ROOT, SequenceController, casepath, measure, pitch, pitch_ticks, read, segments, write, write_table
from servo_response import forecast_tail

SPEC = ROOT/"configs/pitch_servo_mismatch.json"
RUN = ROOT/"runs/pitch_servo_mismatch_v1"
RATES = ("rate_command_degps", "no_load_degps")


def prepare(spec):
    stem = ROOT/spec["reference"]
    parent = stem.parent
    if read(parent/"manifest.json")["status"] != "completed":
        raise ValueError("Incomplete reference batch")
    for rel, digest in read(parent/"input_hashes.json").items():
        if rel.endswith(".py") and hashlib.sha256((ROOT/rel).read_bytes()).hexdigest() != digest:
            raise ValueError(f"Frozen implementation changed: {rel}")
    coarse, fine = [casepath(stem,dt) for dt in spec["steps_s"]]
    template = read(coarse/"case_plan.json")
    nominal = read(coarse/"vehicle.json")["servo"]
    if (template != read(fine/"case_plan.json") or nominal != read(fine/"vehicle.json")["servo"]
            or [nominal[k] for k in RATES] != [60,100] or template["preview_policy"] != "fixed_matched"
            or template["sequence"]["reversals_s"] != [[4,5.25],[5.75,7]]):
        raise ValueError("Unexpected archived reference conditions")
    pitch.archive(RUN,dict(template,study_id=spec["study_id"],date=spec["date"],sensitivity=spec))
    hashes = read(RUN/"input_hashes.json")
    with zipfile.ZipFile(RUN/"source_snapshot.zip","a",zipfile.ZIP_DEFLATED) as bundle:
        bundle.write(SPEC,SPEC.relative_to(ROOT).as_posix())
    files = [SPEC,parent/"refinement.json"]
    for folder in (coarse,fine):
        files.extend(folder/f for f in ("vehicle.json","case_plan.json","controls.json","trajectory.npz","summary.json"))
    for f in files:
        hashes[f.relative_to(ROOT).as_posix()] = hashlib.sha256(f.read_bytes()).hexdigest()
    write(RUN/"input_hashes.json",hashes)
    return template,nominal


def at_speed(template, nominal, scale):
    plan = deepcopy(template)
    plan["servo"] = nominal | {k:nominal[k]*scale for k in RATES}
    # Explicit speeds replace the legacy 60/100 preset for every new model.
    plan["case"]["slow"] = False
    return plan


def verify(path, reference, expected_servo, expected_model):
    plan = read(path/"case_plan.json")
    s, (time, x, _, _, att_error, pos) = trace(path)
    dt = s["physics_dt_s"]
    actual = pitch.VectorPlant(plan,"C",False)
    controller = pitch.VectorPlant(read(path/"controller_plan.json"),"C",False)
    if not (read(path/"vehicle.json")["servo"] == actual.servo == expected_servo
            and read(path/"controller_servo.json") == controller.servo == expected_model):
        raise ValueError("Runtime rate settings do not match registered models")
    with np.load(path/"actuators.npz") as log:
        actuators = log["samples"]
    rows = pitch_ticks(path)
    baseline = pitch_ticks(reference)[:len(rows)]
    if [r["time_s"] for r in rows] != [r["time_s"] for r in baseline]:
        raise ValueError("Controller clocks differ")
    def field(records,key):
        return np.array([r[key] for r in records])
    def correction(records):
        return field(records,"direction_request_x_N")-field(records,"requested_tail_x_N")
    def max_abs(values):
        return float(np.max(np.abs(values)))
    physics_error, forecast_error = 0., 0.
    for t in (4.5,6.5):
        if t >= time[-1]:
            continue
        i = round(t/dt)
        end,_ = actual.raw_step(x[i],actuators[i,6:11],actuators[i,11],dt)
        physics_error = max(physics_error,max_abs(end-x[i+1]))
        row = next(r for r in rows if abs(r["time_s"]-t)<1e-10)
        mid,pred,_ = forecast_tail(controller,x[i],np.array(row["predictor_driver_request"]),
                                   row["desired_angle_rad"],row["response_horizon_s"])
        forecast_error = max(forecast_error,max_abs(mid-row["predicted_mid_state"]),max_abs(pred-row["predicted_end_state"]))
    start,end = plan["pitch_study"]["pitch_window_s"]
    in_pitch = (time>=start)&(time<=end)
    checks = dict(physical_replay=physics_error,controller_prediction_replay=forecast_error,
                  preview_s=max_abs(field(rows,"tail_angle_preview_s")-field(baseline,"tail_angle_preview_s")),
                  preview_force_N=max_abs(correction(rows)-correction(baseline)),
                  magnitude_command_N=max_abs(field(rows,"tail_target_N")-field(baseline,"tail_target_N")),
                  reference_pitch_rad=max_abs(np.array([pitch.pitch_reference(r["time_s"],plan) for r in rows])
                       -np.arctan2(field(rows,"desired_rotation")[:,0,2],field(rows,"desired_rotation")[:,0,0])),
                  peak_position_m=abs(float(pos.max())-s["max_position_error_m"]),
                  peak_attitude_deg=abs(float(att_error[in_pitch].max())-s["max_attitude_tracking_error_deg"]),
                  clock_error_s=max_abs(np.diff(time)-dt),energy_J=abs(float(x[-1,20])-s["electrical_energy_J"]))
    checks["finite"] = bool(np.isfinite(x).all() and np.isfinite(actuators).all())
    checks["passed"] = checks["finite"] and all(v < 1e-9 for k,v in checks.items() if k!="finite")
    write(path/"checks.json",checks)
    if not checks["passed"]:
        raise ValueError(f"Flight verification failed: {path.name}")


def fly(template, nominal, spec, name, dt):
    rates = spec["cases"][name]
    physical = at_speed(template,nominal,rates["physical_scale"])
    physical.update(study_id=spec["study_id"],date=spec["date"],speed_case=name,sensitivity=spec,budget=spec["budget"])
    controller_plan = at_speed(template,nominal,rates["controller_scale"])
    model = pitch.VectorPlant(controller_plan,"C",False)
    path = casepath(RUN/name,dt)
    write(RUN/(path.name+"_conditions.json"),dict(physical=physical,controller=controller_plan))
    def build_controller(plant):
        if model is plant or model.servo is plant.servo:
            raise ValueError("Physical and controller models must be independent")
        return SequenceController(model)
    with pitch.installed(), (RUN/(path.name+".log")).open("x",encoding="utf-8") as log, redirect_stdout(log):
        pitch.legacy.Controller = build_controller
        s = pitch.legacy.flight(physical,path,"C",dt,slow=False)
    write(path/"case_plan.json",physical)
    write(path/"controller_plan.json",controller_plan)
    write(path/"controller_servo.json",model.servo)
    verify(path,casepath(ROOT/spec["reference"],dt),physical["servo"],controller_plan["servo"])
    return path.name,s["task_passed"],s["max_position_error_m"]


def plot(rows,template):
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei","SimHei","DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    fig,(sweep,known) = plt.subplots(2,1,figsize=(8.4,5.6),sharex=True,layout="constrained")
    colors = {"reference":"#414141","slow10":"#0072B2","slow20":"#AE4815","slow30":"#00775A","slow20_known":"#6C5195"}
    labels = {"reference":"原速度","slow10":"慢 10%","slow20":"慢 20%","slow30":"慢 30%","slow20_known":"飞控知道实际速度"}
    for row in rows:
        if row["dt_s"]!=.001:
            continue
        name = row["configuration"]
        with np.load(ROOT/row["source"]/"trajectory.npz") as f:
            states = f["samples"]
        pos = 100*np.linalg.norm(states[:,1:4]-[0,0,template["task"]["altitude_m"]],axis=1)
        if name!="slow20_known":
            sweep.plot(states[:,0],pos,c=colors[name],label=labels[name],lw=1.7)
        if name in ("slow20","slow20_known"):
            known.plot(states[:,0],pos,c=colors[name],label="飞控仍按原速度预测" if name=="slow20" else labels[name],
                       lw=1.9,ls="-" if name=="slow20" else "--")
    for ax in (sweep,known):
        ax.axhline(100*template["acceptance"]["max_position_error_m"],ls=":",c="#444",label="20 cm 上限")
        for start,end in template["sequence"]["reversals_s"]:
            ax.axvspan(start,end,color="#738A94",alpha=.13,zorder=-1)
        ax.set(xlim=(0,12),ylim=(0,None),ylabel="距原位（cm）")
        ax.spines[["top","right"]].set_visible(False)
        ax.legend(ncol=3,fontsize=8,frameon=False)
    sweep.set_title("飞控模型固定时，实际舵机速度对全程偏移的影响")
    known.set_title("同一慢 20% 的舵机，改变飞控预测模型")
    known.set_xlabel("仿真时间（s），阴影为两次换向")
    for ext in ("pdf","png"):
        fig.savefig(ROOT/f"figures/pitch_servo_mismatch.{ext}",dpi=160)
    plt.close(fig)


def main():
    spec = read(SPEC)
    RUN.mkdir(exist_ok=False)
    status = dict(status="running",new_flights={},reused=[])
    write(RUN/"manifest.json",status)
    try:
        template,nominal = prepare(spec)
        with ProcessPoolExecutor(max_workers=4) as pool:
            jobs = [pool.submit(fly,template,nominal,spec,name,dt)
                    for dt in spec["steps_s"] for name in spec["cases"]]
            for job in as_completed(jobs):
                name,passed,peak = job.result()
                status["new_flights"][name] = dict(passed=passed,peak_m=peak)
                write(RUN/"manifest.json",status)
                print(name,passed,round(100*peak,3),flush=True)
        whole,phases,refined = [],[],{}
        for name in ["reference",*spec["cases"]]:
            stem = ROOT/spec["reference"] if name=="reference" else RUN/name
            paths = [casepath(stem,dt) for dt in spec["steps_s"]]
            for path in paths:
                row = measure(path,name)
                s = read(path/"summary.json")
                true_servo = read(path/"vehicle.json")["servo"]
                known_servo = nominal if name=="reference" else read(path/"controller_servo.json")
                row.update(physical_rate_degps=true_servo[RATES[0]],physical_no_load_degps=true_servo[RATES[1]],
                           assumed_rate_degps=known_servo[RATES[0]],assumed_no_load_degps=known_servo[RATES[1]],
                           actual_peak_hinge_speed_degps=s["peak_alpha_rate_degps"])
                whole.append(row)
                phases.extend(segments(path,template,enumerate(template["sequence"]["reversals_s"],1),name,"continuous"))
            if name=="reference":
                status["reused"] = [p.relative_to(ROOT).as_posix() for p in paths]
                refined[name] = read(stem.parent/"refinement.json")["tail_preview"]
            else:
                diff = pitch.compare_steps(template,*paths)
                diff["same_gates"] = read(paths[0]/"summary.json")["checks"] == read(paths[1]/"summary.json")["checks"]
                refined[name] = diff
        write_table(RUN/"comparison.csv",whole)
        write_table(RUN/"phases.csv",phases)
        write(RUN/"refinement.json",refined)
        if not all(v["passed"] and v["same_gates"] for v in refined.values()):
            raise ValueError("Step-size consistency requires review")
        plot(whole,template)
        status["status"] = "completed"
    except Exception:
        status["status"] = "failed"
        (RUN/"error.txt").write_text(traceback.format_exc(),encoding="utf-8")
        raise
    finally:
        write(RUN/"manifest.json",status)


if __name__=="__main__":
    main()
