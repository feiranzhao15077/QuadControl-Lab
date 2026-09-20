"""Dynamics interface package (L4).

Exposes the aggregation data structure and the protocol. The frozen equation itself lives
in ``core/dynamics`` and is **called**, never restated - see
:mod:`simulation.dynamics.model` for why that boundary is load-bearing.
"""

from __future__ import annotations

from simulation.dynamics.model import AggregatedWrench, DynamicsProtocol, RigidBodyDynamics

__all__ = ["AggregatedWrench", "DynamicsProtocol", "RigidBodyDynamics"]
