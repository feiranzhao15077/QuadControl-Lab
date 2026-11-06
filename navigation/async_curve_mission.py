"""An opt-in future-join experiment; physics and every sensor remain with the owner."""

from dataclasses import replace

from navigation.async_curve import AsyncCurveNavigator
from navigation.async_curve_worker import MODEL
from navigation.inertia_viewer_runtime import InertiaViewerMission


class AsyncCurveMission(InertiaViewerMission):
    def __init__(self, *args, async_settings, role="nominal"):
        super().__init__(*args)
        old = self.navigator
        self.navigator = AsyncCurveNavigator(
            old.protocol,
            self.case["start_m"],
            self.case["goal_m"],
            old.source,
            old.plan.limits,
            rolling=old.rolling,
            curve_settings=old.curve_settings,
            settings=old.continuous,
            stop_s=old.stop_s,
            front=old.front,
            sight=old.sight,
            calibration_settings=self.front_camera.config,
            runway=old.runway,
            turn=old.turn,
            async_settings=async_settings,
            role=role,
        )
        self.navigator.map = old.map
        self.async_role = role
        self.protocol["async_planning"] = {"model": MODEL, "settings": async_settings, "role": role}
        self._scene(force=True)

    def open(self, path, event):
        super().open(path, event)
        directory = path / "async-proposals"
        directory.mkdir()
        self.navigator.proposal_directory = directory

    def transform_depth(self, step, packet):
        if (
            self.async_role == "stale"
            and self.navigator.active_splices
            >= self.navigator.async_settings["fault_after_splices"]
            and step.time_s - self.navigator.plan.current.start_s
            >= self.navigator.async_settings.get("fault_after_last_join_s", 0.0)
        ):
            if self.fault_at is None:
                self.fault_at = step.time_s
                self.navigator.event(
                    {
                        "kind": "async_depth_fault",
                        "time_s": step.time_s,
                        "active_splices": self.navigator.active_splices,
                    }
                )
            return replace(packet, timestamp_s=packet.timestamp_s - 0.15)
        return super().transform_depth(step, packet)

    def close(self):
        self.navigator.close()
        super().close()
