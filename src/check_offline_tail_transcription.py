"""Nonzero-tail, nonplanar single-step cross-check against original plant."""
import copy
import hashlib
from pathlib import Path
import numpy as np
from offline_pitch_model import ROOT, Case, write
from core.state import QuadState
from simulation.clock import SimulationClock
from simulation.dynamics import RigidBodyDynamics
from simulation.integrator import RungeKutta4Integrator
from simulation.motors import RotorCommand, RotorState
from experiments.tail_auxiliary.midpoint_response import MidpointPlant, MidpointSimulationPlant
from experiments.tail_auxiliary.maneuver_baseline import ResearchEnvironment

out=ROOT/"runs/offline_pitch_tail_transcription_v1";out.mkdir(exist_ok=False)
conditions=[dict(tail_old=250.,tail_driver=400.),dict(tail_old=1400.,tail_driver=1650.)]
write(out/"conditions.json",dict(purpose="pre-C nonzero-tail/nonplanar one-step check, not full flight",dt_s=.001,cases=conditions))
c=Case("C");rows=[]
for trial in conditions:
    aux=MidpointPlant(c.params,c.cg,c.positions,copy.deepcopy(c.cfg["physical"]))
    aux.environment=ResearchEnvironment(c.cfg);aux.tail_w=trial["tail_old"]
    q=np.array([.9,.2,.25,-.15]);q/=np.linalg.norm(q)
    body=np.r_[[0.,0.,10.],[1.,2.,-.5],q,[3.,-2.,1.]]
    old=np.r_[[500.,490.,510.,520.],trial["tail_old"]]
    driver=np.r_[[550.,530.,500.,510.],trial["tail_driver"]]
    plant=MidpointSimulationPlant(params=c.params,rotor_model=aux,initial_rotor_state=RotorState(old[:4]),
        rotor_positions_body_m=c.positions,dynamics=RigidBodyDynamics(),environment=aux,prepared_rotor_wrench=True)
    clock=SimulationClock(dt_physics_s=.001,dt_control_s=.01,dt_sensor_s=.01,duration_s=.01)
    step=clock.current_step();aux.command=aux.kt[4]*driver[4]**2
    held=plant.advance_input(step,body,RotorCommand(driver[:4]**2))
    aux.advance(.001,0.,QuadState.from_vector(body),held.rotor_forces)
    result=RungeKutta4Integrator().step(derivative=lambda y:plant.state_derivative(step,y,held),state=body,dt_s=.001)
    actual=np.r_[result.state,plant.rotor_state.rotor_speed_radps,aux.tail_w]
    predicted,power=c.f1(np.r_[body,old],driver)
    difference=float(np.max(np.abs(actual-np.asarray(predicted).ravel())))
    power_difference=abs(float(power)-float(aux.power.sum()))
    rows.append(dict(**trial,body_state=body.tolist(),rotor_old=old.tolist(),driver=driver.tolist(),
        predicted=np.asarray(predicted).ravel().tolist(),actual=actual.tolist(),max_state_difference=difference,
        power_difference_W=power_difference,power_W=float(power),governor_fraction=aux.fraction,
        passed=bool(difference<1e-10 and power_difference<1e-8 and aux.fraction==1.)))
write(out/"verification.json",dict(passed=all(r["passed"] for r in rows),cases=rows))
write(out/"provenance.json",{str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [Path(__file__),ROOT/"src/offline_pitch_model.py"]})
assert all(r["passed"] for r in rows)
print([(r["max_state_difference"],r["power_difference_W"]) for r in rows])
