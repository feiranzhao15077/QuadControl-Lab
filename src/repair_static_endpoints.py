"""Retry only five saved boundary solver failures with normalized constraints."""
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.optimize import lsq_linear, minimize

from scan_tail_positions import PoweredTail, ParamLoader, ROOT, WORKTREE, spatial_mass_variant
from analyze_passive import read_json, write_json


def main():
    old = ROOT / "runs/geometry_static_v1"
    out = ROOT / "runs/geometry_static_boundary_repair_v1"
    out.mkdir(exist_ok=False)
    rows, details = read_json(old/"summary.json"), read_json(old/"solutions.json")
    protocol = read_json(old/"protocol.json")
    base = ParamLoader().load(WORKTREE/"configs/quad_params.yaml")
    write_json(out/"conditions.json",dict(reason="status8 at five power-active endpoints; original physical constraint violations <2.3e-7W; retain originals", change="normalize constraints only; same objective, bounds and physical parameters; additionally test convex KKT residual"))
    repairs=[]
    for i,(row,detail) in enumerate(zip(rows,details)):
        for name,sign in [("positive",-1),("negative",1)]:
            if detail[name]["success"]:
                continue
            p,cg,meta=spatial_mass_variant(base,protocol["mass_assumptions"],row["length_m"],row["height_m"],row["distribution"])
            cfg=protocol["physical"]|{k:row[k] for k in ["length_m","height_m","kappa_m"]}
            aux=PoweredTail(p,cg,np.array(meta["rotor_positions_about_new_CoM_m"]),cfg)
            kt=np.r_[np.full(4,aux.kT),cfg["tail_kT"]]
            kq=np.r_[np.full(4,p.motor.torque_coefficient_kQ_Nm_per_radps2),cfg["kappa_m"]*cfg["tail_kT"]]
            coeff=kq/np.r_[np.full(4,.8),.75]/kt**1.5
            eq=aux.matrix[[2,3,5]]
            target=np.r_[p.body.mass_kg*p.environment.gravity_mps2,0,0]
            scale=np.array([10.,1.,.1])
            power=lambda x:float(coeff@np.maximum(x,0)**1.5)
            dpower=lambda x:1.5*coeff*np.sqrt(np.maximum(x,0))
            main=np.array([1.,1,1,1,0])
            result=minimize(lambda x:(sign*float(aux.matrix[4]@x),sign*aux.matrix[4]),
                np.array(detail[name]["thrusts_N"]),method="SLSQP",jac=True,bounds=aux.bound,
                constraints=[dict(type="eq",fun=lambda x:(eq@x-target)/scale,jac=lambda x:eq/scale[:,None]),
                             dict(type="ineq",fun=lambda x:(300-power(x))/300,jac=lambda x:-dpower(x)/300),
                             dict(type="ineq",fun=lambda x:(20-main@x)/20,jac=lambda x:-main/20)],
                options=dict(maxiter=200,ftol=1e-10))
            x=result.x
            active=[]
            if abs(power(x)-300)<1e-4:active.append(dpower(x))
            if abs(main@x-20)<1e-6:active.append(main)
            for j,(low,high) in enumerate(aux.bound):
                if x[j]-low<1e-6:active.append(-np.eye(5)[j])
                if high-x[j]<1e-6:active.append(np.eye(5)[j])
            design=np.column_stack([eq.T,np.array(active).T])
            fit=lsq_linear(design,-sign*aux.matrix[4],bounds=(np.r_[np.full(3,-np.inf),np.zeros(len(active))],np.full(3+len(active),np.inf)),tol=1e-13)
            stationarity=float(np.max(np.abs(design@fit.x+sign*aux.matrix[4])))
            valid=bool(result.success and max(abs(eq@x-target))<1e-7 and power(x)<=300+1e-6 and main@x<=20+1e-7 and stationarity<1e-6)
            repairs.append(dict(row_index=i,endpoint=name,solver_status=int(result.status),success=valid,
                torque_Nm=float(aux.matrix[4]@x),thrusts_N=x.tolist(),electric_W=power(x),
                kkt_stationarity_max=stationarity,objective_change=float(aux.matrix[4]@x-detail[name]["torque_Nm"])))
    write_json(out/"repairs.json",repairs)
    write_json(out/"validation.json",dict(count=len(repairs),all_passed=all(r["success"] for r in repairs)))
    (out/Path(__file__).name).write_bytes(Path(__file__).read_bytes())
    write_json(out/"provenance.json",dict(script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()))
    print(json.dumps(repairs,indent=2))


if __name__=="__main__":main()
