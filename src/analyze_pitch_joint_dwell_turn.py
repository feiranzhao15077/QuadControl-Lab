"""Compare the linear planning predictions with recorded full nonlinear flights."""
import numpy as np

from pitch_joint_dwell_turn import ROOT, RUN, SPEC, casepath, read, samples, write_table


def main():
    spec = read(SPEC)
    fit = read(RUN/"fit.json")
    selection = read(RUN/"selection.json")
    with np.load(RUN/"linearization.npz") as data:
        indices = data["sample_indices_1ms"]
        groups = len(spec["baselines"])
        base = data["baseline_features"].reshape(groups,-1)
        jac = data["derivative_per_N"].reshape(groups,base.shape[1],-1)
    rows = []
    handover = round(spec["handover_s"]/.001)
    for j,(name,stem) in enumerate(spec["baselines"].items()):
        ref = casepath(ROOT/stem,.001)
        plan = read(ref/"case_plan.json")
        limit = plan["acceptance"]["max_position_error_m"]
        baseline = samples(ref)
        plans = {"baseline":[0.]*jac.shape[2],**selection["coefficients"]}
        for variant,coeff in plans.items():
            path = casepath(ROOT/stem if variant=="baseline" else RUN/f"{variant}_{name}",.001)
            s = samples(path)
            ids = indices[indices<len(s)]
            x,v = s[ids,1],s[ids,4]
            values = np.r_[x/limit,(x+spec["position_lookahead_s"]*v)/limit]
            pred = base[j]+jac[j]@coeff
            keep = np.r_[np.arange(len(ids)),len(indices)+np.arange(len(ids))]
            if fit["handover_included"] and handover<len(s):
                values = np.r_[values,s[handover,4]/spec["handover_speed_scale_mps"],
                      (np.rad2deg(s[handover,19])-fit["trim_deg"])/spec["angle_scale_deg"]]
                keep = np.r_[keep,len(pred)-2,len(pred)-1]
            if variant=="baseline" and not np.allclose(values,pred[keep],atol=1e-10,rtol=0):
                raise ValueError("Feature order does not reproduce fitted baseline")
            cut = round(spec["fit_end_s"]/.001)+1
            orig = [0.,0.,plan["task"]["altitude_m"]]
            dist = np.linalg.norm(s[:,1:4]-orig,axis=1)
            common = min(len(s),len(baseline))
            crossing = np.flatnonzero(dist>limit)
            rows.append(dict(speed=name,variant=variant,features_complete=len(keep)==len(pred),
                             predicted_score=max(abs(pred[keep])),actual_score=max(abs(values)),
                             max_feature_error=max(abs(pred[keep]-values)),
                             first_crossing_s=s[crossing[0],0] if len(crossing) else None,
                             common_end_s=s[common-1,0],common_candidate_peak_m=max(dist[:common]),
                             common_baseline_peak_m=max(np.linalg.norm(baseline[:common,1:4]-orig,axis=1)),
                             fit_window_peak_m=max(dist[round(spec["knots_s"][0]/.001):cut]),
                             after_fit_window_peak_m=max(dist[cut:]) if len(dist)>cut else None,
                             handover_x_m=s[handover,1] if handover<len(s) else None,
                             handover_vx_mps=s[handover,4] if handover<len(s) else None,
                             handover_hinge_deg=np.rad2deg(s[handover,19]) if handover<len(s) else None))
    write_table(RUN/"model_vs_flight.csv",rows)


if __name__=="__main__":
    main()
