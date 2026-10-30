"""Research-only preflight admission of sensor-derived heading calibration.

An epoch is an explicit simulation-source binding, not a hardware identity proof.
No truth or injection value is accepted by this API.
"""

import hashlib
import json
import math

MODEL = "INDEPENDENT_PRIOR_HEADING_CONSIDER_V1"
BOUND_MODEL = "INDEPENDENT_PRIOR_HEADING_EPOCH_CONSIDER_V2"
CERTIFICATE_FIELDS = {
    "sensor_epoch",
    "calibration_session",
    "trace_sha256",
    "fit_status",
    "record_complete",
    "end_s",
    "mean_rad",
    "std_rad",
    "linearization_rad",
}


def certificate_id(fields):
    data = json.dumps(fields, sort_keys=True, separators=(",", ":"), allow_nan=False)
    return hashlib.sha256(data.encode()).hexdigest()


def make_certificate(fit, *, complete, trace_sha256, sensor_epoch, calibration_session):
    """Allowlist fit outputs; ignore any audit-only labels and injected errors."""
    fields = {
        "sensor_epoch": sensor_epoch,
        "calibration_session": calibration_session,
        "trace_sha256": trace_sha256,
        "fit_status": fit["status"],
        "record_complete": complete,
        "end_s": fit["end_s"],
        "mean_rad": fit["bias_rad"],
        "std_rad": fit["local_std_rad"],
        "linearization_rad": fit.get("total_linearization_correction_rad"),
    }
    return {**fields, "certificate_id": certificate_id(fields)}


def admit(application):
    if set(application) != {
        "model",
        "certificate",
        "sensor_epoch",
        "application_session",
        "initialization",
    }:
        raise ValueError("Unknown heading calibration application fields")
    if (
        application["model"] not in (MODEL, BOUND_MODEL)
        or application["initialization"] != "INDEPENDENT_STATIONARY_RECORD"
    ):
        raise ValueError("Heading calibration requires a fresh independent stationary record")
    certificate = application["certificate"]
    if set(certificate) != CERTIFICATE_FIELDS | {"certificate_id"}:
        raise ValueError("Unknown calibration certificate fields")
    fields = {k: certificate[k] for k in CERTIFICATE_FIELDS}
    if certificate_id(fields) != certificate["certificate_id"]:
        raise ValueError("Calibration certificate digest mismatch")
    for value in (
        application["sensor_epoch"],
        application["application_session"],
        certificate["sensor_epoch"],
        certificate["calibration_session"],
    ):
        if not isinstance(value, str) or not value:
            raise ValueError("Calibration identities must be nonempty strings")
    if (
        not application["sensor_epoch"]
        or certificate["sensor_epoch"] != application["sensor_epoch"]
    ):
        raise ValueError("Calibration sensor epoch mismatch")
    if (
        not application["application_session"]
        or certificate["calibration_session"] == application["application_session"]
    ):
        raise ValueError("Same-record calibration reuse is unsupported")
    digest = certificate["trace_sha256"]
    if (
        not isinstance(digest, str)
        or len(digest) != 64
        or any(c not in "0123456789abcdef" for c in digest)
    ):
        raise ValueError("Missing raw calibration trace digest")
    if type(certificate["record_complete"]) is not bool:
        raise ValueError("Invalid completeness field")
    numeric = [certificate[k] for k in ("end_s", "mean_rad", "std_rad", "linearization_rad")]
    usable = all(type(v) in (int, float) and math.isfinite(v) for v in numeric)
    report = {
        "active": False,
        "model": application["model"],
        "certificate_id": certificate["certificate_id"],
        "sensor_epoch": application["sensor_epoch"],
        "mean_rad": certificate["mean_rad"],
        "std_rad": certificate["std_rad"],
    }
    if (
        not usable
        or not certificate["record_complete"]
        or certificate["fit_status"] != "SUFFICIENT_LOCAL_INFORMATION"
        or certificate["end_s"] < 798.8 - 1e-8
        or certificate["std_rad"] <= 0
        or 1.96 * certificate["std_rad"] > 0.0015
        or not 0 <= certificate["linearization_rad"] <= 0.02
    ):
        return {**report, "decision": "INFORMATION_REFUSED_KEEP_LEGACY"}
    if abs(certificate["mean_rad"]) > 0.01:
        return {**report, "decision": "LOCAL_RANGE_REFUSED_KEEP_LEGACY"}
    if abs(certificate["mean_rad"]) <= 1.96 * certificate["std_rad"]:
        return {**report, "decision": "ZERO_COMPATIBLE_KEEP_LEGACY"}
    return {**report, "active": True, "decision": "ACTIVATE_SHARED_BIAS_CONSIDER"}


def create_estimator(config, application, *, gravity_mps2):
    from estimation.navigation.delayed import navigation_estimator

    report = admit(application)
    if not report["active"]:
        if application["model"] == BOUND_MODEL:
            raise ValueError("Epoch-bound calibration requires an active signed prior")
        return navigation_estimator(config, gravity_mps2=gravity_mps2), report
    if config.get("delayed_position_fusion"):
        raise ValueError("Calibrated heading with delayed fusion is not implemented")
    from estimation.navigation.heading_consider import HeadingConsiderEstimator

    return HeadingConsiderEstimator(config, report, gravity_mps2=gravity_mps2), report
