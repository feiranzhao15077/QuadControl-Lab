"""Post-run diagnostic of braking room and hinge command around the first crossing."""
import numpy as np

from analyze_pitch_heldout_overlap import braking_bound
from pitch_double_reversal import pitch_ticks
from pitch_two_knot_additivity import ROOT, RUN, SPEC, casepath, crossing, read, samples, source, write_table


def inspect(path,variant,dt):
    s = samples(path)
    r = braking_bound(path,s,dt)
    ticks = pitch_ticks(path)
    times = np.array([x["time_s"] for x in ticks])
    commands = np.rad2deg([x["desired_angle_rad"] for x in ticks])
    cap = read(path/"vehicle.json")["servo"]["command_limit_deg"]
    at_limit = np.isclose(commands,-cap,rtol=0.,atol=1e-8)
    plan = read(path/"case_plan.json")
    origin = [0,0,plan["task"]["altitude_m"]]
    first = crossing(s[:,0],np.linalg.norm(s[:,1:4]-origin,axis=1),plan["acceptance"]["max_position_error_m"])
    i = int(np.searchsorted(times,r["t_s"],side="right")-1)
    j = int(np.searchsorted(times,first,side="right")-1)
    k = i
    while k>0 and at_limit[k-1]:
        k -= 1
    return dict(r,variant=variant,first_crossing_s=first,hold_entry_cmd_deg=commands[i],
                hold_entry_actual_deg=np.rad2deg(s[round(r["t_s"]/dt),19]),
                continuous_limit_start_s=times[k] if at_limit[i] else None,
                at_rear_limit_through_crossing=bool(first>=r["t_s"] and np.all(at_limit[i:j+1])),
                crossing_actual_deg=np.rad2deg(s[round(first/dt),19]),crossing_vx_mps=s[round(first/dt),4])


if __name__=="__main__":
    spec = read(SPEC)
    prior = read(ROOT/read(ROOT/spec["source_spec"])["prior_spec"])
    dt = spec["steps_s"][0]
    paths = [(source(spec,prior,"slow15",node,dt),name) for node,name in ((0,"zero"),(2,"best_single"))]
    paths.append((casepath(RUN/"slow15",dt),"joint"))
    write_table(RUN/"hold_entry_diagnosis.csv",[inspect(p,name,dt) for p,name in paths])
