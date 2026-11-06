"""Optional admitted inertia solve around the qualified estimated L1 mission."""

from navigation.reused_viewer_runtime import ReusedDepthViewerMission
from simulation.dynamics.admitted_inertia import MODEL


class InertiaViewerMission(ReusedDepthViewerMission):
    def __init__(self, *args):
        super().__init__(*args)
        self.protocol["angular_solve_execution"] = MODEL
