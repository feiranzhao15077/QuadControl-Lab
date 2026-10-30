"""Post-fit signed/zero evidence classification; never changes control or fit."""


def classify_offset(fit, *, complete):
    if not complete:
        return "INCOMPLETE_RECORD"
    if fit["status"] != "SUFFICIENT_LOCAL_INFORMATION":
        return "INSUFFICIENT_INFORMATION"
    center, half = fit["bias_rad"], fit["local_95_halfwidth_rad"]
    if center - half > 0:
        return "POSITIVE_OFFSET"
    if center + half < 0:
        return "NEGATIVE_OFFSET"
    return "ZERO_COMPATIBLE"
