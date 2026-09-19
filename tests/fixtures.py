"""Shared synthetic test data (imported by ``conftest.py`` and by test modules).

SYNTHETIC TEST PARAMETERS - NOT THE VEHICLE
-------------------------------------------
``configs/quad_params.yaml`` deliberately keeps every physical value ``null``
(ruling N-1 / D-027 defers them to the configuration stage). A ``null`` value is a
hard error at load time (check V1), so the real file *cannot* be loaded - and that
guard is itself under test.

The dynamics/motor/mixer tests therefore use **injected synthetic parameter sets**
built through the sanctioned in-memory path (``ParamLoader.from_mapping``). This is
not a workaround: it is the documented test-injection contract (C8), and it is the
correct way to verify physics invariants, because every expected answer can be
derived analytically from the synthetic values.

The numbers below are round values chosen for arithmetic clarity (1 kg, 0.125 m
arm). They must NEVER be copied into ``configs/quad_params.yaml``: they are not the
vehicle, and no simulation result may cite them as such.
"""

from __future__ import annotations

import copy
from typing import Any

# ---------------------------------------------------------------------------
# Synthetic constants - chosen so every expected result is computable by hand
# ---------------------------------------------------------------------------
SYNTHETIC_MASS_KG = 1.0
SYNTHETIC_ARM_LENGTH_M = 0.125
SYNTHETIC_KT_N_PER_RADPS2 = 1.7e-5
SYNTHETIC_KQ_NM_PER_RADPS2 = 2.9e-7
SYNTHETIC_OMEGA_MAX_RADPS = 1000.0
SYNTHETIC_GRAVITY_MPS2 = 9.80665
SYNTHETIC_IXX_KGM2 = 0.01
SYNTHETIC_IYY_KGM2 = 0.01
SYNTHETIC_IZZ_KGM2 = 0.02
SYNTHETIC_ROTOR_COUNT = 4

#: Schema version the synthetic mapping declares. It tracks
#: ``configs/quad_params.yaml`` deliberately: the two files are built by the same
#: loader, so a schema bump must be reflected in both or the fixture stops
#: representing a loadable file. Existing tests assert against this constant (or the
#: repository config) rather than a literal, so a bump changes one line.
SYNTHETIC_SCHEMA_VERSION = "2.4.0"

# ---------------------------------------------------------------------------
# Synthetic control parameters (Phase 3B-3a)
# ---------------------------------------------------------------------------
# These are ROUND FIXTURE NUMBERS, distinct from the repository baseline on purpose:
# a test that accidentally read the baseline would then fail loudly instead of
# passing by coincidence. Bands are kept low so that the frozen cascade separation
# condition of ``attitude_controller_design.md`` AT-N7 (kp_att <= kp_rate / 5) holds
# in the fixture as well: 2.0 <= 10.0 / 5 = 2.0.
SYNTHETIC_KP_RATE = 10.0
SYNTHETIC_KI_RATE = 1.0
SYNTHETIC_KD_RATE = 0.1
SYNTHETIC_KP_ATT = 2.0
SYNTHETIC_MAX_TILT_RAD = 0.5
SYNTHETIC_MAX_YAW_RATE_RADPS = 1.5

#: a = L / sqrt(2): in-plane projection of each rotor position (formula X-3).
SYNTHETIC_ARM_PROJECTION_M = SYNTHETIC_ARM_LENGTH_M / (2.0**0.5)


def synthetic_param_mapping() -> dict[str, Any]:
    """Return a fresh, complete, ``confirmed`` parameter mapping."""
    return copy.deepcopy(
        {
            "meta": {
                "schema_version": SYNTHETIC_SCHEMA_VERSION,
                "status": "confirmed",
                "confirmed_by": "synthetic-test-fixture",
                "confirmed_at": "1970-01-01T00:00:00Z",
                "units_policy": "SI",
                "frames_ref": "docs/theory/coordinate_convention.md",
                "policy_ref": "docs/parameter_management.md",
                "note": "SYNTHETIC TEST FIXTURE - not the vehicle.",
            },
            "body": {
                "mass_kg": SYNTHETIC_MASS_KG,
                "inertia_kgm2": {
                    "Ixx": SYNTHETIC_IXX_KGM2,
                    "Iyy": SYNTHETIC_IYY_KGM2,
                    "Izz": SYNTHETIC_IZZ_KGM2,
                },
                "inertia_products_kgm2": {"Ixy": 0.0, "Ixz": 0.0, "Iyz": 0.0},
                "com_offset_body_m": {"x": 0.0, "y": 0.0, "z": 0.0},
                "drag_coefficient_linear_body": {"x": 0.0, "y": 0.0, "z": 0.0},
                "drag_coefficient_angular_body": {"x": 0.0, "y": 0.0, "z": 0.0},
            },
            "frame": {
                "layout": "X",
                "rotor_count": SYNTHETIC_ROTOR_COUNT,
                "arm_length_m": SYNTHETIC_ARM_LENGTH_M,
                "rotor_plane_offset_body_m": 0.0,
                # Frozen X numbering (CF-2/CF-3): 0=FR 1=FL 2=RL 3=RR, spins +-1.
                "rotors": [
                    {"id": 0, "spin": -1},
                    {"id": 1, "spin": 1},
                    {"id": 2, "spin": -1},
                    {"id": 3, "spin": 1},
                ],
            },
            "motor": {
                "thrust_coefficient_kT_N_per_radps2": SYNTHETIC_KT_N_PER_RADPS2,
                "torque_coefficient_kQ_Nm_per_radps2": SYNTHETIC_KQ_NM_PER_RADPS2,
                "thrust_curve_order": 2,
                "thrust_curve_coefficients": None,
                "first_order_time_constant_s": 0.0,
                "omega_min_radps": 0.0,
                "omega_max_radps": SYNTHETIC_OMEGA_MAX_RADPS,
                "command_lower_bound": 0.0,
                "command_upper_bound": 1.0,
                "rotor_direction_unbalance": 0.0,
            },
            "mixer": {
                "mixing_matrix": None,
                "allocation_method": "analytic_inverse",
                "saturation_strategy": "SA-3",
                "allocator_output": "n_omega_squared",
                "torque_sign_convention_ref": "docs/theory/coordinate_convention.md",
            },
            "environment": {
                "gravity_mps2": SYNTHETIC_GRAVITY_MPS2,
                "air_density_kgpm3": 0.0,
                "wind_velocity_world_mps": {"x": 0.0, "y": 0.0, "z": 0.0},
                "ground_effect_enabled": False,
            },
            "estimation": {
                "imu_accel_noise_std_mps2": 0.0,
                "imu_gyro_noise_std_radps": 0.0,
                "imu_bias_random_walk": 0.0,
                "estimator": "ideal",
            },
            # Control-design groups. Since schema 2.3.0 the rate and attitude groups are
            # TYPED and REQUIRED (the Phase 3B designs are frozen), and the two
            # feedforward switches are real booleans (D-039) - never 0/1 floats. The
            # altitude/position loops have no frozen design yet (Phase 4) and stay null.
            "control": {
                "rate": {
                    "kp_rate_roll": SYNTHETIC_KP_RATE,
                    "kp_rate_pitch": SYNTHETIC_KP_RATE,
                    "kp_rate_yaw": SYNTHETIC_KP_RATE,
                    "ki_rate_roll": SYNTHETIC_KI_RATE,
                    "ki_rate_pitch": SYNTHETIC_KI_RATE,
                    "ki_rate_yaw": SYNTHETIC_KI_RATE,
                    "kd_rate_roll": SYNTHETIC_KD_RATE,
                    "kd_rate_pitch": SYNTHETIC_KD_RATE,
                    "kd_rate_yaw": SYNTHETIC_KD_RATE,
                    "integral_limit_body_rad": 2.0,
                    "u_max_body_radps2": 30.0,
                    "torque_limit_body_Nm": 2.0,
                    "enable_rate_ff": True,
                    "enable_gyro_ff": True,
                },
                "attitude": {
                    "kp_att_roll": SYNTHETIC_KP_ATT,
                    "kp_att_pitch": SYNTHETIC_KP_ATT,
                    "kp_att_yaw": SYNTHETIC_KP_ATT,
                    "max_tilt_rad": SYNTHETIC_MAX_TILT_RAD,
                    "max_yaw_rate_radps": SYNTHETIC_MAX_YAW_RATE_RADPS,
                },
                "altitude": None,
                "position": None,
                "limits": {"max_thrust_N": None},
            },
        }
    )


def broken(mapping: dict[str, Any], path: str, value: object) -> dict[str, Any]:
    """Set the dotted ``path`` inside ``mapping`` to ``value`` and return it."""
    node: Any = mapping
    parts = path.split(".")
    for part in parts[:-1]:
        node = node[part]
    node[parts[-1]] = value
    return mapping
