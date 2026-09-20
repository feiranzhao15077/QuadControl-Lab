"""Scheduler package (L4).

The simulation loop and its callback contract. See :mod:`simulation.scheduler.model` for
why the layers are reached through injected callbacks, and for the step order that
preserves causality and the zero-order hold.
"""

from __future__ import annotations

from simulation.scheduler.model import (
    ControlCallback,
    DynamicsCallback,
    PlantInputCallback,
    SchedulerHooks,
    SensorCallback,
    SimulationScheduler,
    StepOutcome,
)

__all__ = [
    "ControlCallback",
    "DynamicsCallback",
    "PlantInputCallback",
    "SchedulerHooks",
    "SensorCallback",
    "SimulationScheduler",
    "StepOutcome",
]
