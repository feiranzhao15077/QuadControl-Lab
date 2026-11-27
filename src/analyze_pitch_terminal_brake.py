"""Compare requested direction, rate target and integrated hinge angle from saved flights."""
import numpy as np

from pitch_terminal_brake import ROOT, RUN, SPEC, casepath, pitch_ticks, read, write_table


def diagnose(dt, spec):
    old = casepath(ROOT/spec["baselines"]["slow15"], dt)
    new = casepath(RUN/"slow15", dt)
    with np.load(old/"trajectory.npz") as a, np.load(new/"trajectory.npz") as b:
        baseline, brake = a["samples"], b["samples"]
    old_rows, new_rows = pitch_ticks(old), pitch_ticks(new)
    t = np.array([r["time_s"] for r in new_rows])
    if not np.array_equal(t, [r["time_s"] for r in old_rows]):
        raise ValueError("Different control clocks")
    active = np.array([r.get("brake_correction_N",0.) < -1e-10 for r in new_rows])
    first, last = np.flatnonzero(active)[[0,-1]]
    servo = read(old/"vehicle.json")["servo"]
    vmax = servo["rate_command_degps"]
    ids = np.rint(t/dt).astype(int)
    cmd_old, cmd_new = [np.rad2deg([r["desired_angle_rad"] for r in rows]) for rows in (old_rows,new_rows)]
    hinge_old, hinge_new = [np.rad2deg(s[ids,19]) for s in (baseline,brake)]
    # This is the angle loop's negative rate target fraction, not the integrated hinge rate.
    frac = -np.tanh(servo["angle_gain_per_s"]*(cmd_old-hinge_old)/vmax)
    onset = first
    while onset > 0 and frac[onset-1] >= .99:
        onset -= 1
    if frac[onset] < .99:
        raise ValueError("No uninterrupted 99% interval at first intervention")
    i = int(np.argmax(np.where(active, np.abs(cmd_new-cmd_old), -1.)))
    during = (brake[:,0] >= t[first]) & (brake[:,0] < t[last]+read(new/"case_plan.json")["task"]["control_dt_s"])
    end = np.flatnonzero(np.isclose(t,7,atol=1e-10,rtol=0))[0]
    return dict(dt_s=dt, first_correction_s=t[first], last_corrected_tick_s=t[last],
                baseline_99pct_commanded_rear_rate_onset_s=t[onset],
                baseline_min_fraction_of_rear_rate_target_at_corrected_ticks=float(frac[active].min()),
                max_command_angle_difference_deg=abs(cmd_new[i]-cmd_old[i]), max_difference_time_s=t[i],
                baseline_command_there_deg=cmd_old[i], brake_command_there_deg=cmd_new[i],
                max_actual_angle_diff_during_correction_deg=np.rad2deg(abs(brake[during,19]-baseline[during,19])).max(),
                actual_at_turn_end_deg=hinge_new[end], commanded_at_turn_end_deg=cmd_new[end])


if __name__ == "__main__":
    spec = read(SPEC)
    write_table(RUN/"hinge_diagnosis.csv", [diagnose(dt,spec) for dt in spec["steps_s"]])
