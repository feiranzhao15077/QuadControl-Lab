"""Compare recorded peaks on common time support after the shorter flight stopped."""
import numpy as np

from pitch_heldout_slow15 import RUN, SPEC, casepath, pitch, read, write_table


def braking_bound(path, states, dt):
    plan = read(path/"case_plan.json")
    plant = pitch.VectorPlant(plan,"C",False)
    end = plan["sequence"]["reversals_s"][-1][-1]
    hold = plan["sequence"]["dwell_s"]
    tol = np.deg2rad(plan["pitch_study"]["max_attitude_tracking_error_deg"])
    pitch_hold = pitch.pitch_reference(end,plan)
    if not np.allclose(plant.main_matrix[:3], [[0]*4,[0]*4,[1]*4]):
        raise ValueError("Bound requires nonnegative main thrust along body z")
    knots = plan["pitch_study"]["pitch_knots_s_deg"]
    if not any(a==end and b>=end+hold and p==q for (a,p),(b,q) in zip(knots,knots[1:])):
        raise ValueError("Expected a constant-pitch hold")
    if not tol < pitch_hold < np.pi/2:
        raise ValueError("Body-z must point toward positive world x throughout the attitude tolerance")
    x, vx = states[round(end/dt),[1,4]]
    margin = plan["acceptance"]["max_position_error_m"]-x
    thrust = plan["reserve"]["cap_N"]
    decel = thrust/plant.mass  # Give the tail all of its thrust in -x; omit forward main thrust.
    if not (vx>0 and margin>0 and vx/decel<=hold):
        raise ValueError("Stopping-distance comparison is outside this hold")
    return dict(dt_s=dt, t_s=end, x_m=x, vx_mps=vx, margin_to_x_limit_m=margin,
                tail_cap_N=thrust,mass_kg=plant.mass, optimistic_decel_mps2=decel,
                minimum_forward_travel_m=vx**2/(2*decel),required_decel_mps2=vx**2/(2*margin),
                time_to_zero_at_optimistic_decel_s=vx/decel)


def main():
    spec = read(SPEC)
    if read(RUN/"manifest.json")["status"] != "completed":
        raise ValueError("Comparison needs a completed simulation batch")
    rows, bounds = [], []
    for dt in spec["steps_s"]:
        trajectories = {}
        for name in spec["sources"]:
            path = casepath(RUN/name,dt)
            with np.load(path/"trajectory.npz") as f:
                trajectories[name] = f["samples"]
        n = min(len(s) for s in trajectories.values())
        time = trajectories["original"][:n,0]
        bounds.append(braking_bound(casepath(RUN/"candidate",dt),trajectories["candidate"],dt))
        for name,s in trajectories.items():
            if not np.array_equal(time,s[:n,0]):
                raise ValueError("Common-grid time samples differ")
            path = casepath(RUN/name,dt)
            altitude = read(path/"case_plan.json")["task"]["altitude_m"]
            distance = np.linalg.norm(s[:n,1:4]-[0,0,altitude],axis=1)
            i = int(np.argmax(distance))
            full_dist = np.linalg.norm(s[:,1:4]-[0,0,altitude],axis=1)
            j = int(np.argmax(full_dist))
            rows.append(dict(horizon=name,dt_s=dt,common_end_s=float(time[-1]),
                             common_peak_m=float(distance[i]),common_peak_time_s=float(time[i]),
                             common_end_signed_x_m=float(s[n-1,1]),common_end_vx_mps=float(s[n-1,4]),
                             recorded_end_s=float(s[-1,0]),recorded_peak_m=float(full_dist[j]),
                             recorded_peak_time_s=float(s[j,0]),recorded_peak_signed_x_m=float(s[j,1])))
    write_table(RUN/"common_window.csv",rows)
    write_table(RUN/"braking_bound.csv",bounds)


if __name__=="__main__":
    main()
