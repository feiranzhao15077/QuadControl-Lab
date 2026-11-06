"""Bitwise checks of the prepared equation against the frozen core equations."""

import numpy as np

from core.dynamics.rigid_body import state_derivative
from core.params import ParamLoader, load_params
from core.state import QuadState, quaternion_from_euler_zyx
from simulation.dynamics.admitted_inertia import AdmittedInertiaEquation
from tests.fixtures import synthetic_param_mapping


def test_admitted_inertia_preserves_full_derivatives():
    coupled = synthetic_param_mapping()
    coupled["body"]["inertia_products_kgm2"] = {"Ixy": 0.002, "Ixz": 0.001, "Iyz": -0.0005}
    params_cases = [
        load_params("configs/quad_params.yaml"),
        ParamLoader().from_mapping(synthetic_param_mapping()),
        ParamLoader().from_mapping(coupled),
    ]
    rng = np.random.default_rng(20261105)
    for params in params_cases:
        prepared = AdmittedInertiaEquation(params)
        for i in range(200):
            omega = rng.normal(size=3)
            if i < 8:
                omega = np.array([(-0.0 if i & (1 << axis) else 0.0) for axis in range(3)])
            state = QuadState(
                position_world_m=rng.normal(size=3),
                velocity_world_mps=rng.normal(size=3),
                attitude_wb=quaternion_from_euler_zyx(*rng.uniform(-1.0, 1.0, 3)),
                angular_velocity_body_radps=omega,
            )
            inputs = {
                "state": state,
                "total_thrust_N": float(rng.uniform(0.0, 20.0)),
                "torque_body_Nm": rng.normal(size=3),
                "force_dist_world_N": None if i % 2 else rng.normal(size=3),
                "torque_dist_body_Nm": None if i % 3 else rng.normal(size=3),
            }
            reference = state_derivative(params=params, **inputs).as_vector()
            assert prepared.state_derivative(**inputs).as_vector().tobytes() == reference.tobytes()
