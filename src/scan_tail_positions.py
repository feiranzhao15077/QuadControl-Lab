"""Static location screening. No time trajectories or hardware fit are generated."""
import csv
import hashlib
import itertools
import json
import sys
import zipfile
from pathlib import Path

import numpy as np
from scipy.optimize import linprog, minimize

from analyze_passive import read_json, write_json

ROOT = Path(__file__).resolve().parents[1]
WORKTREE = ROOT / "quadcontrol_worktree"
sys.path.insert(0, str(WORKTREE))
from core.dynamics import inertia_tensor_body_kgm2
from core.mixer.geometry import rotor_positions_body_m
from core.params import ParamLoader
from experiments.tail_auxiliary.geometry_study import spatial_mass_variant
from experiments.tail_auxiliary.passive_comparison import ShiftedFourRotorMixer
from experiments.tail_auxiliary.powered_tail import PoweredTail, tail_column


def pitch_endpoint(aux, params, coeff, sign):
    matrix = aux.matrix
    rows = matrix[[2,3,5]]
    desired = np.array([params.body.mass_kg*params.environment.gravity_mps2,0,0])
    initial = np.r_[aux.passive.inverse @ np.r_[desired[0],0,0,0] * aux.kT, 0.]
    def power(u):
        return float(coeff @ np.maximum(u, 0)**1.5)
    result = minimize(lambda u: (sign*float(matrix[4]@u), sign*matrix[4]), initial,
        method="SLSQP", jac=True, bounds=aux.bound,
        constraints=[dict(type="eq", fun=lambda u: rows@u-desired, jac=lambda u: rows),
                     dict(type="ineq", fun=lambda u: 20-sum(u[:4]), jac=lambda u: np.array([-1.,-1,-1,-1,0])),
                     dict(type="ineq", fun=lambda u: 300-power(u), jac=lambda u: -1.5*coeff*np.sqrt(np.maximum(u,0)))],
        options=dict(ftol=1e-10,maxiter=150))
    valid = bool(result.success and np.max(np.abs(rows@result.x-desired)) < 1e-7
                 and power(result.x) <= 300+1e-6 and sum(result.x[:4]) <= 20+1e-7)
    return dict(success=valid, solver_status=int(result.status), message=str(result.message),
                torque_Nm=float(matrix[4]@result.x), electric_W=power(result.x), thrusts_N=result.x.tolist())


def main():
    out = ROOT / "runs/geometry_static_v1"
    out.mkdir(exist_ok=False)
    protocol = read_json(ROOT / "configs/geometry_position.json")
    write_json(out / "protocol.json", protocol)
    base = ParamLoader().load(WORKTREE / "configs/quad_params.yaml")
    scan = protocol["geometry_scan"]
    grid = list(itertools.product(scan["lengths_m"], scan["heights_m"], scan["distributions"], [.012]))
    grid += [(L,0.,"tip_servo",k) for L in scan["lengths_m"] for k in scan["kappa_additional_m"]]
    rows, details = [], []
    main_positions = rotor_positions_body_m(base)
    for L,h,dist,kappa in grid:
        params, cg, meta = spatial_mass_variant(base, protocol["mass_assumptions"], L,h,dist)
        positions = np.array(meta["rotor_positions_about_new_CoM_m"])
        cfg = protocol["physical"] | dict(length_m=L,height_m=h,kappa_m=kappa)
        aux = PoweredTail(params,cg,positions,cfg)
        main = aux.matrix[3:,:4]
        compensation = linprog(np.ones(4), A_eq=main, b_eq=-aux.column[3:], bounds=[(0,None)]*4, method="highs")
        if not compensation.success:
            raise RuntimeError("unit-tail torque compensation LP failed")
        gamma = float(sum(compensation.x))
        maximum = linprog(aux.matrix[2], A_eq=aux.matrix[3:], b_eq=np.zeros(3),
                          A_ub=[[1,1,1,1,0]], b_ub=[20], bounds=aux.bound, method="highs")
        kt = np.r_[np.full(4,aux.kT), cfg["tail_kT"]]
        kq = np.r_[np.full(4,params.motor.torque_coefficient_kQ_Nm_per_radps2), kappa*cfg["tail_kT"]]
        eta = np.r_[np.full(4,cfg["main_eta"]),cfg["tail_eta"]]
        coeff = kq/eta/kt**1.5
        maxpower = float(coeff@np.maximum(maximum.x,0)**1.5)
        # If the unconstrained optimum is within the power cap it also proves
        # the optimum of the power-constrained subset. No extra optimization.
        if not maximum.success or maxpower > 300+1e-6:
            raise RuntimeError("static bound requires explicit power-constrained follow-up")
        pos, neg = pitch_endpoint(aux,params,coeff,-1), pitch_endpoint(aux,params,coeff,1)
        tensor = inertia_tensor_body_kgm2(params)
        tail = np.array([-L,0,h])
        dxy = np.linalg.norm(main_positions[:,:2]-tail[:2],axis=1).min()
        d3 = np.linalg.norm(main_positions-tail,axis=1).min()
        row = dict(length_m=L,height_m=h,distribution=dist,kappa_m=kappa,
            added_mass_g=1000*meta["added_mass_kg"],cg_x_m=float(cg[0]),cg_z_m=float(cg[2]),
            Iyy_kgm2=float(tensor[1,1]),Ixz_kgm2=float(tensor[0,2]),
            main_compensation_N_per_N_tail=gamma,
            pitch_only_lower_bound_N_per_N_tail=float((L+cg[0])/(-positions[2,0])),
            max_inverted_balanced_upward_N=float(-maximum.fun),
            inverted_hover_possible=bool(-maximum.fun >= params.body.mass_kg*params.environment.gravity_mps2),
            inverted_optimum_model_W=maxpower,
            pitch_positive_Nm=pos["torque_Nm"],pitch_negative_Nm=neg["torque_Nm"],
            pitch_positive_radps2=pos["torque_Nm"]/float(tensor[1,1]),
            pitch_negative_radps2=neg["torque_Nm"]/float(tensor[1,1]),
            pitch_solver_passed=bool(pos["success"] and neg["success"]),
            horizontal_tail_pitch_per_N_m=float(tail_column(tail-cg,90,1,kappa)[4]),
            coplanar_main_diameter_bound_m=float(2*(dxy-.127/2-.01)),
            conservative_sphere_gap_D150_m=float(d3-(.150+.127)/2-.01),
            conservative_sphere_gap_D200_m=float(d3-(.200+.127)/2-.01),
            conservative_sphere_gap_D250_m=float(d3-(.250+.127)/2-.01))
        rows.append(row)
        details.append(dict(geometry=meta,unit_tail_main_N=compensation.x.tolist(),
                            inverted_optimum_thrusts_N=maximum.x.tolist(),positive=pos,negative=neg))
    write_json(out/"summary.json",rows)
    write_json(out/"solutions.json",details)
    with (out/"summary.csv").open("w",encoding="utf-8",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    # Analytic zero-net-force boundary; moments are origin-independent at Fnet=0.
    a = abs(main_positions[0,0])
    qm = base.motor.torque_coefficient_kQ_Nm_per_radps2/base.motor.thrust_coefficient_kT_N_per_radps2
    validation=dict(rows=len(rows),all_pitch_solves_passed=all(r["pitch_solver_passed"] for r in rows),
        any_inverted_hover=any(r["inverted_hover_possible"] for r in rows),
        net_upward_sign_boundary_L_m={str(k):float(a*(1-k/qm)) for k in [.008,.012,.020]},
        geometry_sign_matches_analytic=all((r["main_compensation_N_per_N_tail"]<1)==(r["length_m"]<a*(1-r["kappa_m"]/qm)) for r in rows))
    write_json(out/"validation.json",validation)
    paths=[Path(__file__),ROOT/"configs/geometry_position.json",WORKTREE/"configs/quad_params.yaml"]
    paths += [WORKTREE/f"experiments/tail_auxiliary/{n}.py" for n in ["geometry_study","passive_comparison","powered_tail"]]
    with zipfile.ZipFile(out/"source_snapshot.zip","w",zipfile.ZIP_DEFLATED) as z:
        for f in paths:z.write(f,str(f.relative_to(ROOT)))
    write_json(out/"provenance.json",{str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in paths})
    print(json.dumps(validation,indent=2))
    print(json.dumps([r for r in rows if r["height_m"]==0 and r["distribution"]=="tip_servo" and r["kappa_m"]==.012],indent=2))


if __name__ == "__main__":
    main()
