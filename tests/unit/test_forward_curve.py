"""The fixed body-forward adapter must sample integer-valued JSON range settings."""

from types import SimpleNamespace

import numpy as np

from core.state import stationary_state
from navigation.forward_curve import SOURCE, ForwardCamera
from simulation.integrator import RungeKutta4Integrator
from simulation.runner import SimulationRunner, SimulationSpec
from simulation.scheduler import SchedulerHooks


def test_front_camera_samples_independent_fixed_view_with_integer_range():
    trunk = SimpleNamespace(id="trunk", low=(1.9, -.5, 0.), high=(2.1, .5, 4.))
    world = SimpleNamespace(low=(-8., -8., 0.), high=(8., 8., 8.), boxes=(trunk,))
    camera = ForwardCamera(world, {"beam_bound_arithmetic_guard_m": 1e-6}, -1., {
        "camera": {"horizontal_fov_deg": 120, "vertical_fov_deg": 120,
                   "range_m": 4, "width": 12, "height": 8},
        "noise_seed": 7, "range_error_bound_m": .02,
    })
    frames = []
    held_input = object()
    hooks = SchedulerHooks(
        on_sensor_context=lambda step, state, held: frames.append(camera.sample(step, state)),
        on_dynamics=lambda step, vector, held: np.zeros_like(vector),
        on_plant_input=lambda step, state, command: held_input,
    )
    SimulationRunner(integrator=RungeKutta4Integrator()).run(
        spec=SimulationSpec(dt_physics_s=.001, dt_control_s=.001, dt_sensor_s=.001, duration_s=.002),
        initial_state=stationary_state(altitude_m=2.5).as_vector(), hooks=hooks,
        initial_plant_input=held_input,
    )
    assert [(f.sequence, f.view_index, f.source) for f in frames] == [
        (0, 0, SOURCE), (1, 0, SOURCE),
    ]
    for frame in frames:
        assert frame.ranges_m.dtype == np.float64
        assert frame.hit_mask.any() and frame.ranges_m.min() < 2.1
        assert np.all(frame.free_radius_m <= frame.ranges_m)
