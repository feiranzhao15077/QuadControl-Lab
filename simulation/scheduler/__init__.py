"""Scheduler package (L4).

The simulation loop and its callback contract. See :mod:`simulation.scheduler.model` for
why the layers are reached through injected callbacks, and for the step order that
preserves causality and the zero-order hold.
"""

from __future__ import annotations

from simulation.scheduler.model import (
    CommittedState,
    ControlCallback,
    DynamicsCallback,
    PlantInputCallback,
    SchedulerHooks,
    SensorCallback,
    SensorContextCallback,
    SimulationScheduler,
    StepOutcome,
)

__all__ = [
    "CommittedState",
    "ControlCallback",
    "DynamicsCallback",
    "PlantInputCallback",
    "SchedulerHooks",
    "SensorCallback",
    "SensorContextCallback",
    "SimulationScheduler",
    "StepOutcome",
]
