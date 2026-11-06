"""Composition adapter for the opt-in core inertia equation."""

from core.dynamics.admitted_inertia import MODEL, AdmittedDiagonalSolver, AdmittedInertiaEquation
from simulation.dynamics.prepared import PreparedRigidBodyDynamics

__all__ = ["MODEL", "AdmittedDiagonalSolver", "AdmittedInertiaDynamics", "AdmittedInertiaEquation"]


class AdmittedInertiaDynamics(PreparedRigidBodyDynamics):
    def __init__(self, params):
        self.equation = AdmittedInertiaEquation(params)
