"""Sensor interface package (L4).

Data structures, the sensor protocol and the V1 ideal IMU. Read the module docstring of
:mod:`simulation.sensors.model` for the frozen principle - a controller receives a
*measurement*, never the true state - and for the two disciplines (specific force, and a
zero standard deviation consuming no randomness) that are easiest to get wrong.
"""

from __future__ import annotations

from simulation.sensors.model import IdealImu, ImuMeasurement, SensorModelProtocol

__all__ = ["IdealImu", "ImuMeasurement", "SensorModelProtocol"]
