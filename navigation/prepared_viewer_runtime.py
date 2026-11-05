"""Explicit state/IMU execution option for the existing certified viewer mission."""

from navigation.curve_viewer_runtime import ViewerRunwayMission
from navigation.prepared_imu import MODEL


class PreparedViewerRunwayMission(ViewerRunwayMission):
    def __init__(self, *args):
        super().__init__(*args)
        self.protocol["state_imu_execution"] = MODEL
