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

__all__ = [
    "ActuatorTrace",
    "ClosedLoopAssemblyError",
    "ClosedLoopSimulationLog",
    "ControlTrace",
    "ObservationTrace",
    "PlantInput",
    "PlantTrace",
    "SimulationLog",
    "SimulationPlant",
    "SimulationRunner",
    "SimulationSpec",
    "V1ClosedLoopRunner",
]
