"""Explicit reused-cross sensor option around the already qualified viewer mission."""

from navigation.prepared_viewer_runtime import PreparedViewerRunwayMission
from navigation.reused_beam import MODEL
from navigation.reused_depth import ReusedScreenedDepth


class ReusedDepthViewerMission(PreparedViewerRunwayMission):
    def __init__(self, *args):
        super().__init__(*args)
        extension = self.protocol["mission"]["support_plane_extension_min_m"]
        self.depth_sensor = ReusedScreenedDepth(self.world, self.protocol["sensor"], extension)
        self.front_camera.sensor = ReusedScreenedDepth(
            self.world, self.front_camera.config, extension
        )
        self.protocol["beam_clip_execution"] = MODEL
