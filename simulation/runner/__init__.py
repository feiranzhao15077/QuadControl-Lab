"""Runner package (L4).

Assembly and the log object. :class:`SimulationPlant` connects existing layer authorities
without owning a physical equation; :mod:`simulation.runner.model` owns the run result.
"""

from __future__ import annotations

from simulation.runner.assembly import PlantInput, SimulationPlant
from simulation.runner.closed_loop import (
    ActuatorTrace,
    ClosedLoopAssemblyError,
    ClosedLoopSimulationLog,
    ControlTrace,
    ObservationTrace,
    PlantTrace,
    V1ClosedLoopRunner,
)
from simulation.runner.model import SimulationLog, SimulationRunner, SimulationSpec
from simulation.runner.sensor_context import PlantAccelerationProvider, SensorContext

__all__ = [
    "ActuatorTrace",
    "ClosedLoopAssemblyError",
    "ClosedLoopSimulationLog",
    "ControlTrace",
    "ObservationTrace",
    "PlantInput",
    "PlantAccelerationProvider",
    "PlantTrace",
    "SimulationLog",
    "SimulationPlant",
    "SimulationRunner",
    "SensorContext",
    "SimulationSpec",
    "V1ClosedLoopRunner",
]
