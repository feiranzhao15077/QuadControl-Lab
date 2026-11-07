"""Independent polynomial, stop-law and full spatial-proof audit for the component."""

import hashlib
import json

import numpy as np

from tools.accept_continuous_curve import pva
from tools.accept_curve_speed import reference_stop_displacement_bound, verify_runway_spans


def verify(space, certificate, settings):
    # Deliberately reconstruct identity here, without the candidate implementation.
    def canonical(value):
        if isinstance(value, dict):
            return {k: canonical(v) for k, v in value.items()
                    if k not in {"wall_s", "certificate_sha256"}}
        return [canonical(v) for v in value] if isinstance(value, list) else value

    assert certificate["model"] == "MOVING_ENDPOINT_AND_INDEPENDENT_STOP_TAIL_COMPONENT_V1"
    assert certificate["scope"] == "COMPONENT_ONLY_NOT_RUNTIME_CUTOVER_OR_FLIGHT_ACCEPTANCE"
    assert certificate["accepted"] and certificate["reason"] == "MAIN_AND_TAIL_FULL_VOLUME_COVERED"
    assert hashlib.sha256(json.dumps(canonical(certificate), sort_keys=True,
                                     separators=(",", ":"), allow_nan=False).encode()).hexdigest() \
        == certificate["certificate_sha256"]
    for key in ("limits", "tracking_budget_m", "stop_distance_m", "stop_duration_s",
                "split_depth", "spatial_depth"):
        assert certificate[key] == settings[key]
    assert set(certificate["proofs"]) == {"main", "tail"}
    audits = {}
    charge = 0.
    for name, proof in certificate["proofs"].items():
        assert proof["controls_enu_m"] == certificate[name + "_controls_enu_m"]
        assert proof["start_s"] == certificate[name + "_start_s"]
        assert proof["duration_s"] == certificate[name + "_duration_s"]
        assert proof["stop_duration_s"] == settings["stop_duration_s"]
        assert proof["spatial_depth"] == settings["spatial_depth"]
        audits[name] = verify_runway_spans(
            space, proof, settings["limits"], settings["split_depth"], require_axis=False,
        )
        bound = reference_stop_displacement_bound(proof)
        assert bound <= certificate["reference_stop_displacement_bounds_m"][name] + 2e-9
        assert bound + 2 * settings["tracking_budget_m"] <= settings["stop_distance_m"]
        charge += np.linalg.norm(np.diff(proof["controls_enu_m"], axis=0), axis=1).sum()
    assert abs(charge - certificate["combined_control_polygon_m"]) <= 1e-10
    main, tail = (certificate["proofs"][key] for key in ("main", "tail"))
    end_s = main["start_s"] + main["duration_s"]
    assert tail["start_s"] == end_s
    assert tail["duration_s"] == settings["stop_duration_s"]
    endpoint = pva(main, end_s)
    np.testing.assert_allclose(endpoint, pva(tail, end_s), atol=1e-10, rtol=0.)
    p, v, a = endpoint
    duration = tail["duration_s"]
    end = p + duration * v / 2 + duration**2 * a / 12
    expected = np.array([p, p + duration * v / 5,
                         p + 2 * duration * v / 5 + duration**2 * a / 20, end, end, end])
    np.testing.assert_allclose(expected, tail["controls_enu_m"], atol=1e-10, rtol=0.)
    np.testing.assert_allclose(pva(tail, end_s + duration)[1:], 0., atol=1e-10, rtol=0.)
    return {"status": "PASS", "main_and_tail": audits, "c2_join": True,
            "original_stop_law": True, "tail_terminal_rest": True,
            "terminal_velocity_mps": v.tolist()}
