"""Audit each new flight once; declare conditional quarter-step follow-ups."""
import argparse
from collections import Counter
from copy import deepcopy
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
from analyze_motion_boundary import audit, ParamLoader, read_json, samples, write_json

ROOT=Path(__file__).resolve().parents[1]


def compare(left,right):
    a,_=samples(left/"physics.npz");b,_=samples(right/"physics.npz")
    common,ia,ib=np.intersect1d(np.rint(a[:,0]*1e6).astype(int),np.rint(b[:,0]*1e6).astype(int),return_indices=True)
    x,y=a[ia,1:14],b[ib,1:14]
    cosine=np.abs(np.sum(x[:,6:10]*y[:,6:10],axis=1))/(np.linalg.norm(x[:,6:10],axis=1)*np.linalg.norm(y[:,6:10],axis=1))
    angles=np.rad2deg(2*np.arccos(np.clip(cosine,0,1)))
    values=dict(position_m=float(np.max(np.linalg.norm(x[:,:3]-y[:,:3],axis=1))),
        attitude_deg=float(np.max(angles)),
        body_rate_radps=float(np.max(np.linalg.norm(x[:,10:]-y[:,10:],axis=1))),
        common_end_s=float(common[-1]/1e6),common_samples=len(common))
    p=read_json(left.parent/"protocol.json")["validation"]
    values["within_old_diagnostic_limits"]=values["position_m"]<=p["dt_position_m"] and values["attitude_deg"]<=p["dt_attitude_deg"] and values["body_rate_radps"]<=p["dt_rate_radps"]
    return values


def main():
    parser=argparse.ArgumentParser();parser.add_argument("--stage",choices=["initial","quarter"],default="initial")
    args=parser.parse_args()
    out=ROOT/("runs/allocator_robustness_analysis_v1" if args.stage=="initial" else "runs/allocator_robustness_quarter_analysis_v1")
    out.mkdir(exist_ok=False)
    batches=["medium","hard","half"] if args.stage=="initial" else ["quarter"]
    rows,checks,files=[],[],[Path(__file__)]
    for batch in batches:
        dataset=ROOT/f"runs/allocator_robustness_{batch}_v1"
        assert read_json(dataset/"manifest.json")["status"]=="completed"
        protocol=read_json(dataset/"protocol.json");base=ParamLoader().load(dataset/"quad_params.yaml")
        for s in read_json(dataset/"summary.json"):
            folder=dataset/s["id"]
            row,check=audit(folder,s,protocol,base)
            records=[json.loads(line) for line in (folder/"allocation.jsonl").read_text().splitlines()]
            # Historical audit counts accepted differently; replace that label
            # with explicit new semantics, keeping raw solver outcomes separate.
            row.pop("solver_fallbacks");row.pop("rejected_trials")
            row.update(batch=batch,physics_dt_s=read_json(folder/"conditions.json")["physics_dt_s"],
                selected_seed_retained=sum(r["selection_status"]=="seed_retained" for r in records),
                selected_nonconverged_candidate=sum(r["selection_status"]=="nonconverged_feasible_candidate" for r in records),
                trial_statuses=dict(Counter(str(t["status"]) for r in records for t in r["trials"])),
                failed_solver_trials=sum(not t["success"] for r in records for t in r["trials"]),
                improved_over_best_seed=sum(r["objective"]<r["best_seed_objective"]-1e-10 for r in records),
                selected_repaired_candidate=sum(r["selected_candidate"]["repair_max_driver_radps"]>1e-8 for r in records),
                max_candidate_repair_driver_radps=max(r["selected_candidate"]["repair_max_driver_radps"] for r in records),
                ground=s["abort_reason"]=="ground_plane_reached",checks=s["checks"])
            check["checks"]["strict_feasibility"]=all(r["selected_constraint_min"]>=0 for r in records)
            check["checks"]["seed_dominance"]=all(r["objective"]<=r["best_seed_objective"]+1e-10 for r in records)
            rows.append(row);checks.append(check)
        files.extend(f for f in dataset.rglob("*") if f.is_file())
    comparisons=[]
    for row in rows:
        if row["batch"] not in ["half","quarter"]:continue
        v=row["vehicle"]
        left=ROOT/f"runs/allocator_robustness_{'hard' if args.stage=='initial' else 'half'}_v1"/f"robust_hard_{v}{'' if args.stage=='initial' else '_dt_half'}"
        right=ROOT/f"runs/allocator_robustness_{row['batch']}_v1"/row["id"]
        c=compare(left,right)
        sa,sb=read_json(left/"summary.json"),read_json(right/"summary.json")
        c.update(vehicle=v,left=str(left.relative_to(ROOT)),right=str(right.relative_to(ROOT)),
            same_pass_classification=sa["passed"]==sb["passed"],
            same_ground_event=sa["abort_reason"]==sb["abort_reason"])
        comparisons.append(c)
    write_json(out/"summary.json",rows);write_json(out/"step_comparisons.json",comparisons)
    write_json(out/"validation.json",dict(audits=checks,all_passed=all(all(c["checks"].values()) for c in checks)))
    with (out/"summary.csv").open("w",newline="",encoding="utf-8") as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    if args.stage=="initial":
        affected=[r["vehicle"] for r in comparisons if not r["within_old_diagnostic_limits"]]
        if affected:
            p=deepcopy(read_json(ROOT/"configs/allocator_robustness_half.json"))
            p["protocol_id"]="allocator_robustness_quarter_v1"
            p["cases"]=[c for c in p["cases"] if c["vehicle"] in affected]
            for c in p["cases"]:c["id"]=c["id"].replace("dt_half","dt_quarter");c["physics_dt_s"]=.00025
            p["selection_reason"]="Predeclared follow-up:1ms/0.5ms pair exceeds old trajectory limits; affected vehicles only; no policy changes"
            with (ROOT/"configs/allocator_robustness_quarter.json").open("x",encoding="utf-8") as f:json.dump(p,f,ensure_ascii=False,indent=2)
        write_json(out/"conditional_followup.json",dict(affected_vehicles=affected,required=bool(affected)))
    write_json(out/"input_hashes.json",{str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in files})
    print(json.dumps(dict(rows=[{k:r[k] for k in ["id","passed","tracking_deg","rate_error_radps","ground","tail_peak_N","failed_solver_trials","selected_nonconverged_candidate"]} for r in rows],comparisons=comparisons,all_audits_pass=all(all(c["checks"].values()) for c in checks)),indent=2))


if __name__=="__main__":main()
