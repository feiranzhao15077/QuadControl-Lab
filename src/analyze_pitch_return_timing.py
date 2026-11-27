"""Read back the fore-aft hinge sign changes during the return, using recorded flights."""
import argparse
from pathlib import Path

import numpy as np

from pitch_double_reversal import pitch_ticks
from pitch_paired_amplitudes import ROOT, casepath, read, reference_path, samples, write_table


def diagnose(path,amp,dt,end_turn,gate):
    s = samples(path)
    ticks = pitch_ticks(path)
    t = np.asarray([r["time_s"] for r in ticks])
    cmd = np.rad2deg([r["desired_angle_rad"] for r in ticks])
    hinge = np.rad2deg(s[:,19])
    servo = read(path/"vehicle.json")["servo"]
    indices = np.rint(t/dt).astype(int)
    forward_rate_fraction = np.tanh(servo["angle_gain_per_s"]*(cmd-hinge[indices])/servo["rate_command_degps"])
    high_rate = np.flatnonzero((t>=end_turn)&(forward_rate_fraction>=.99))
    after = s[:,0]>=end_turn
    # The comparison follows negative-to-positive crossings during the prescribed-pitch phase.
    stop = t[-1]
    candidates = np.flatnonzero((t>=end_turn)&(cmd>=0)&(np.r_[cmd[0],cmd[:-1]]<0))
    actual = np.flatnonzero(after&(s[:,0]<=stop)&(hinge>=0)&(np.r_[hinge[0],hinge[:-1]]<0))
    start_cmd = t[candidates[0]] if len(candidates) else None
    start_actual = s[actual[0],0] if len(actual) else None
    rear = np.flatnonzero(after&(s[:,1]<-gate))
    row = dict(amplitude_N=amp,dt_s=dt,positive_command_s=start_cmd,positive_hinge_s=start_actual,
               crossing_time_difference_s=start_actual-start_cmd if start_actual is not None and start_cmd is not None else None,
               first_forward_rate_target_99pct_s=t[high_rate[0]] if len(high_rate) else None,
               rear_crossing_s=None,rear_velocity_mps=None,last_control_s=None,requested_deg=None,actual_deg=None)
    if len(rear):
        i = rear[0]
        row.update(rear_crossing_s=s[i,0],rear_velocity_mps=s[i,4],actual_deg=hinge[i])
        if s[i,0]<=stop:
            k = np.searchsorted(t,s[i,0],side="right")-1
            row.update(last_control_s=t[k],requested_deg=cmd[k])
    return row


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config",type=Path)
    spec = read(parser.parse_args().config)
    run = ROOT/"runs"/spec["study_id"]
    dt = spec["steps_s"][0]
    cases = [(spec["reference_amplitude_N"],reference_path(spec,"slow15",dt))]
    cases.extend((amp,casepath(run/f"{label}_slow15",dt)) for label,amp in spec["candidate_amplitudes_N"].items())
    gate = read(cases[0][1]/"case_plan.json")["acceptance"]["max_position_error_m"]
    write_table(run/"return_timing.csv",[diagnose(p,amp,dt,spec["early_window_s"][1],gate) for amp,p in cases])
