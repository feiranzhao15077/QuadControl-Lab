"""Conditional straight-arm obstruction screen; not a 3D hardware clearance test."""
import hashlib
import json
from pathlib import Path

import numpy as np

from scan_tail_positions import ROOT, WORKTREE, ParamLoader, rotor_positions_body_m
from analyze_passive import read_json, write_json


def main():
    out=ROOT/"runs/geometry_clearance_diagnostic_v1"
    out.mkdir(exist_ok=False)
    protocol=read_json(ROOT/"configs/geometry_position.json")
    base=ParamLoader().load(WORKTREE/"configs/quad_params.yaml")
    motors=rotor_positions_body_m(base)
    radius=.127/2
    conditions=dict(reason="rotor-to-rotor spacing alone can miss central arm obstruction",
        assumptions="straight radial main arms from original center to each motor, in z=0 plane, zero thickness; stationary tail disk radius63.5mm at the chosen z",
        limitations="main arm cross-section, body, brackets, blade flex and wake unknown; h!=0 only clears the zero-thickness plane, not the real aircraft",
        shaft_or_fuselage_clearance_verified=False)
    write_json(out/"conditions.json",conditions)
    rows=[]
    for L in protocol["geometry_scan"]["lengths_m"]:
        center=np.array([-L,0.])
        distances=[]
        for r in motors[:,:2]:
            fraction=np.clip(center@r/(r@r),0,1)
            distances.append(float(np.linalg.norm(center-fraction*r)))
        for h in protocol["geometry_scan"]["heights_m"]:
            rows.append(dict(length_m=L,height_m=h,min_horizontal_distance_to_radial_arm_m=min(distances),
                disk_crosses_assumed_arm_centerline=bool(h==0 and min(distances)<radius),
                fuselage_clearance_unknown=True))
    write_json(out/"summary.json",rows)
    write_json(out/"bounds.json",dict(coplanar_zero_thickness_arm_clearance_requires_L_gt_m=radius*np.sqrt(2),
        nominal_balanced_upward_propulsion_requires_L_lt_m=abs(motors[0,0])*(1-.012/.02),
        conditional_coplanar_ranges_overlap=False))
    (out/Path(__file__).name).write_bytes(Path(__file__).read_bytes())
    write_json(out/"provenance.json",dict(code_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()))
    print(json.dumps([r for r in rows if r["length_m"]==.06],indent=2))


if __name__=="__main__":main()
