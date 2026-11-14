"""Quasi-static vectoring authority; no synthetic trajectory or instantaneous-servo flight."""
import csv
import hashlib
from pathlib import Path
import sys
import zipfile
from copy import deepcopy
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
REPO = ROOT/'quadcontrol_worktree'
sys.path.insert(0,str(REPO))
from core.params import ParamLoader
from experiments.tail_auxiliary.geometry_study import vehicle_factory
from experiments.tail_auxiliary.response_power import ResponsePlant
from full_inversion_baseline import read, write


def main():
    plan=read(ROOT/'configs/single_axis_authority_plan.json')
    source=ROOT/plan['source']; protocol=read(source/'protocol.json')
    base=ParamLoader().load(source/'quad_params.yaml')
    out=ROOT/'runs/single_axis_authority_v1';out.mkdir(exist_ok=False)
    write(out/'plan.json',plan)
    rows=[]; validations=[]
    for vehicle in 'ABC':
        points=[(angle,force,0.) for angle in plan['angles_deg'] for force in plan['tail_thrust_N']] if vehicle=='C' else [(0.,0.,angle) for angle in plan['reference_body_pitch_deg']]
        for angle,force,body_pitch in points:
            physical=deepcopy(protocol['physical']);physical.update(tilt_deg=angle,main_lag_s=.03)
            if vehicle!='C':physical['tail_cap_N']=0.
            params,cg,positions,meta=vehicle_factory(base,protocol,dict(vehicle=vehicle),physical)
            p=ResponsePlant(params,cg,positions,physical)
            target_Fz=params.body.mass_kg*params.environment.gravity_mps2/np.cos(np.deg2rad(body_pitch))
            target=np.array([target_Fz,0.,0.,0.])
            main=np.linalg.solve(p.matrix[[2,3,4,5],:4],target-p.column[[2,3,4,5]]*force)
            thrust=np.r_[main,force]
            wrench=p.matrix@thrust
            r=np.array([-.2,0.,0.])-cg
            d=np.array([np.sin(np.deg2rad(angle)),0.,np.cos(np.deg2rad(angle))])
            ft=force*d
            independent_force=np.array([0.,0.,main.sum()])+ft
            spins=np.array([int(rotor.spin) for rotor in params.frame.rotors])
            independent_torque=np.cross(positions,np.column_stack([np.zeros(4),np.zeros(4),main])).sum(axis=0)
            independent_torque[2]-=float(np.sum(spins*p.kq[:4]/p.kt[:4]*main))
            independent_torque+=np.cross(r,ft)-physical['spin']*physical['kappa_m']*ft
            residual=float(np.max(np.abs(wrench[[2,3,4,5]]-target)))
            independent_error=float(np.max(np.abs(np.r_[independent_force,independent_torque]-wrench)))
            nonnegative=bool(np.all(thrust>=0))
            within_individual=bool(np.all(thrust<=p.kt*p.wmax**2+1e-10))
            main_cap=bool(main.sum()<=20+1e-10)
            motor_speeds=np.sqrt(thrust/p.kt) if nonnegative else None
            power=float(np.sum(p.kq*motor_speeds**3/p.eta)) if nonnegative else None
            power_checks={str(reserve):bool(power is not None and power+reserve<=300+1e-9) for reserve in plan['servo_power_reserve_W']}
            basic=nonnegative and within_individual and main_cap and residual<1e-9
            pitch=np.deg2rad(body_pitch)
            Fx_world=float(wrench[0]*np.cos(pitch)+wrench[2]*np.sin(pitch))
            Fz_world=float(-wrench[0]*np.sin(pitch)+wrench[2]*np.cos(pitch))
            row=dict(vehicle=vehicle,tail_angle_deg=angle,body_pitch_deg=body_pitch,tail_thrust_N=force,
                     mass_kg=params.body.mass_kg,cg_m=cg.tolist(),main_thrusts_N=main.tolist(),
                     body_wrench_N_Nm=wrench.tolist(),horizontal_acceleration_mps2=Fx_world/params.body.mass_kg,
                     world_vertical_force_error_N=Fz_world-params.body.mass_kg*params.environment.gravity_mps2,
                     steady_propulsion_W=power,required_motor_speeds_radps=None if motor_speeds is None else motor_speeds.tolist(),
                     nonnegative_thrusts=nonnegative,individual_limits=within_individual,main_limit=main_cap,
                     power_reserve_checks=power_checks,feasible_by_reserve_W={k:basic and ok for k,ok in power_checks.items()},
                     balance_residual_N_Nm=residual,independent_wrench_error=independent_error)
            rows.append(row);validations.append(residual<1e-9 and independent_error<1e-9 and abs(row['world_vertical_force_error_N'])<1e-9)
    # Local quasi-static input Jacobian: main forces, tail magnitude and tilt.
    alpha=np.deg2rad(30.);d=np.array([np.sin(alpha),0.,np.cos(alpha)])
    da=np.array([np.cos(alpha),0.,-np.sin(alpha)])
    col=np.r_[d,np.cross(r,d)-physical['spin']*physical['kappa_m']*d]
    derivative=np.r_[da,np.cross(r,da)-physical['spin']*physical['kappa_m']*da]
    ranks=dict(main_only=int(np.linalg.matrix_rank(p.matrix[:,:4])),
               main_plus_tilted_tail_magnitude_and_angle_at_1N=int(np.linalg.matrix_rank(np.column_stack([p.matrix[:,:4],col,derivative]))),
               semantics='Quasi-static wrench-map rank, not full nonlinear state controllability or unconstrained6DoF flight')
    forward=next(row for row in rows if row['vehicle']=='C' and row['tail_angle_deg']==90 and row['tail_thrust_N']==4)
    reverse=next(row for row in rows if row['vehicle']=='C' and row['tail_angle_deg']==-90 and row['tail_thrust_N']==4)
    result=dict(checks_passed=all(validations),sample_count=len(rows),time_domain_runs=0,quasi_static_rank=ranks,
                C_forward_sample=forward,C_reverse_sample=reverse,
                original_5deg_acceleration_mps2=base.environment.gravity_mps2*np.tan(np.deg2rad(5)),
                nominal_C_Fx_bound_N=4.,nominal_bound_note='At zero body tilt and unchanged4N tail cap,only the tail supplies Fx; |Fx|<=4N. Reaching this bound with feasible trim proves this ideal static bound for the assumed directions, not dynamic reachability.',
                feasible_C_samples_10W_reserve=sum(r['vehicle']=='C' and r['feasible_by_reserve_W']['10'] for r in rows),
                rows=rows)
    write(out/'results.json',result)
    with (out/'samples.csv').open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    paths={Path(__file__),ROOT/'configs/single_axis_authority_plan.json',source/'protocol.json',source/'quad_params.yaml'}
    for module in list(sys.modules.values()):
        name=getattr(module,'__file__',None)
        if name:
            path=Path(name).resolve()
            if path.suffix=='.py' and (path.is_relative_to(REPO) or path.parent==ROOT/'src'):paths.add(path)
    with zipfile.ZipFile(out/'source_snapshot.zip','w',zipfile.ZIP_DEFLATED) as z:
        for path in sorted(paths):z.writestr(path.relative_to(ROOT).as_posix(),path.read_bytes())
    write(out/'manifest.json',dict(status='completed' if result['checks_passed'] else 'failed',python=sys.version,numpy=np.__version__,
          input_sha256={p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in paths},
          semantics='Static algebra only; no new trajectory simulation or hardware result'))
    print(__import__('json').dumps({k:v for k,v in result.items() if k!='rows'},indent=2))
    assert result['checks_passed']


if __name__=='__main__':main()
