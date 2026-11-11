"""Declared frozen-input ablations; no closed-loop flight here."""
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import traceback
import zipfile

import numpy as np

ROOT=Path(__file__).resolve().parents[1]
WORK=ROOT/"quadcontrol_worktree"
sys.path.insert(0,str(WORK))
from experiments.tail_auxiliary import dynamic_allocation as da
from experiments.tail_auxiliary.robust_allocation import RobustDynamicPlant
from diagnose_roll_numerics import construct

OUT=ROOT/"runs/allocator_robustness_offline_v1"
NUMERIC=dict(normalize_objective=True,scaled_ftol=1e-11)


def read(p):return json.loads(p.read_text(encoding="utf-8"))


def write(p,x):p.write_text(json.dumps(x,ensure_ascii=False,indent=2,allow_nan=False),encoding="utf-8")


def main():
    OUT.mkdir(exist_ok=False)
    plan=read(ROOT/"configs/allocator_robustness_plan.json");write(OUT/"protocol.json",plan)
    manifest=dict(status="running");write(OUT/"manifest.json",manifest)
    try:
        proc=subprocess.run([sys.executable,"-m","unittest","tests.unit.test_tail_auxiliary_robust.TestCertifiedAllocation",
            "tests.unit.test_tail_auxiliary_dynamic.TestPredictiveAllocation"],cwd=WORK,capture_output=True,text=True)
        (OUT/"unit_tests.txt").write_text(proc.stdout+proc.stderr,encoding="utf-8")
        if proc.returncode:raise RuntimeError("targeted unit tests failed; see unit_tests.txt")
        inputs=read(ROOT/"runs/roll_numerical_diagnostic_v1/frozen_summary.json")
        results=[]
        variants=["normalized_only_original_selection","certified_selection_only_original_scale","combined"]
        for variant in variants:
            dest=OUT/variant;dest.mkdir()
            for index,r in enumerate(inputs):
                folder=ROOT/"runs/motion_boundary_roll360_v1"/f"roll360_hard_{r['vehicle']}"
                cfg,params,cg,positions=construct(folder)
                physical=deepcopy(cfg["physical"])
                physical["allocator"]["numerics"]=NUMERIC|dict(normalize_objective=variant!="certified_selection_only_original_scale")
                plant=(da.DynamicPlant if variant=="normalized_only_original_selection" else RobustDynamicPlant)(params,cg,positions,physical)
                plant.observed_old=np.array(r["input_old_radps"])
                plant.observed_rate=np.array(r["input_body_rate_radps"])
                plant.previous_x=np.array(r["input_previous_driver_radps"])/1000
                plant.time,plant.dt,plant.dtc=r["time_s"],r["dt_s"],.01
                target=np.array(r["input_requested_wrench"])
                original=da.minimize
                if variant=="normalized_only_original_selection":
                    divisor=max(1.,float(np.sum((target/np.array(physical["allocator"]["wrench_scales_N_Nm"]))**2)))
                    def scaled_minimize(fun,start,**kwargs):
                        def obj(x):
                            value,grad=fun(x);return value/divisor,grad/divisor
                        kwargs["options"]=kwargs["options"]|dict(ftol=NUMERIC["scaled_ftol"])
                        return original(obj,start,**kwargs)
                    da.minimize=scaled_minimize
                try:plant(target[3:],target[2],params,cfg["max_collective_N"])
                finally:da.minimize=original
                row=plant.allocation_rows[-1]
                write(dest/f"{index:02d}_{r['vehicle']}_{r['key']}.json",dict(input=r,output=row))
                results.append(dict(variant=variant,input_index=index,vehicle=r["vehicle"],key=r["key"],
                    objective=row["objective"],old_objective=r["selected"]["objective"],
                    driver_radps=row["driver_radps"],constraint_min=row["selected_constraint_min"],
                    best_seed_objective=row.get("best_seed_objective"),selection_status=row.get("selection_status"),
                    solver_success=row["solver_success"],accepted=row["accepted"],
                    trial_failures=sum(not t["success"] for t in row["trials"])))
            print(json.dumps(dict(variant=variant,completed=len(inputs))),flush=True)
        write(OUT/"summary.json",results)
        stats=[]
        for variant in variants:
            rows=[r for r in results if r["variant"]==variant]
            micro=[r for r in rows if r["vehicle"]=="C" and r["key"] in ["cycle256_state0_warm0_dt1000","cycle256_repeat","cycle256_minus","cycle256_plus"]]
            values=np.array([r["driver_radps"] for r in micro])
            stats.append(dict(variant=variant,strict_feasible=all(r["constraint_min"]>=0 for r in rows),
                historical_feasible=all(r["constraint_min"]>=-1e-8 for r in rows),
                solver_failed_trials=sum(r["trial_failures"] for r in rows),
                seed_dominance=all(r["best_seed_objective"] is None or r["objective"]<=r["best_seed_objective"]+1e-10 for r in rows),
                worse_than_old_count=sum(r["objective"]>r["old_objective"]+1e-5 for r in rows),
                micro_max_driver_spread_radps=float(np.max(np.ptp(values,axis=0))),
                micro_statuses=[r["selection_status"] if r["selection_status"] else r["accepted"] for r in micro]))
        combined=stats[-1]
        gate=combined["strict_feasible"] and combined["seed_dominance"] and combined["micro_max_driver_spread_radps"]<=.1
        write(OUT/"validation.json",dict(targeted_unit_tests_passed=True,ablations=stats,closed_loop_gate_passed=gate))
        manifest.update(status="completed",solver_calls=len(results),closed_loop_gate_passed=gate)
        print(json.dumps(dict(stats=stats,closed_loop_gate_passed=gate),indent=2),flush=True)
    except Exception:
        manifest.update(status="failed",error=traceback.format_exc());raise
    finally:
        files=[Path(__file__),ROOT/"configs/allocator_robustness_plan.json",ROOT/"runs/roll_numerical_diagnostic_v1/frozen_summary.json",
            WORK/"experiments/tail_auxiliary/robust_allocation.py",WORK/"tests/unit/test_tail_auxiliary_robust.py"]
        write(OUT/"input_hashes.json",{str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files})
        with zipfile.ZipFile(OUT/"source_snapshot.zip","w",zipfile.ZIP_DEFLATED) as z:
            for folder in ["experiments/tail_auxiliary","tests/unit"]:
                for p in (WORK/folder).rglob("*.py"):z.write(p,p.relative_to(WORK).as_posix())
            z.write(Path(__file__),"analysis/"+Path(__file__).name)
        write(OUT/"manifest.json",manifest)


if __name__=="__main__":main()
