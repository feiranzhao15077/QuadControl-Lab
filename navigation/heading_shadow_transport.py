"""Fixed-size numeric ring and lossless cross-process sensor snapshot codec."""

import numpy as np

from navigation.heading_observability import SensorSample

PACKED_MODEL = "ASYNC_HEADING_SHADOW_PACKED_V2"
NUMERIC_ONLY_MODEL = "ASYNC_HEADING_SHADOW_NUMERIC_ONLY_V3"


class NumericWindow:
    """One bounded ring. Snapshots always own their buffer before submission."""

    def __init__(self, capacity):
        if type(capacity) is not int or capacity < 4:
            raise ValueError("Numeric sensor ring requires at least four slots")
        self.data = np.empty((capacity, 16), dtype=np.float64)
        self.next = self.count = 0

    def clear(self):
        """Invalidate retained slots; snapshots cannot expose any previous record."""
        self.next = self.count = 0

    def append(self, sample):
        self._write(
            sample.time_s,
            sample.force,
            sample.delta_velocity,
            sample.delta_angle,
            sample.interval_s,
            sample.position,
            sample.heading,
        )

    def append_packet(self, packet):
        self._write(
            packet.imu.time_s,
            packet.imu.specific_force_body_mps2,
            packet.delta_velocity_body_mps,
            packet.delta_angle_body_rad,
            packet.integrated_dt_s,
            packet.position.position_enu_m if packet.position else None,
            packet.heading.yaw_rad if packet.heading else None,
        )

    def _write(self, time_s, force, velocity, angle, interval, position, heading):
        row = self.data[self.next]
        row[0] = time_s
        row[1:4] = force
        row[4:7] = velocity if velocity is not None else 0.0
        row[7:10] = angle if angle is not None else 0.0
        row[10] = interval
        row[11:14] = position if position is not None else 0.0
        row[14] = heading if heading is not None else 0.0
        row[15] = (
            (velocity is not None)
            + 2 * (angle is not None)
            + 4 * (position is not None)
            + 8 * (heading is not None)
        )
        self.next = (self.next + 1) % len(self.data)
        self.count = min(self.count + 1, len(self.data))

    def snapshot(self):
        if self.count < len(self.data):
            result = self.data[: self.count].copy()
        elif self.next == 0:
            result = self.data.copy()
        else:
            result = np.concatenate((self.data[self.next :], self.data[: self.next]))
        result.setflags(write=False)
        return result


def unpack_window(data, references):
    """Executed only in the owned worker, including Python object reconstruction."""
    if (
        not isinstance(data, np.ndarray)
        or data.dtype != np.float64
        or data.ndim != 2
        or data.shape[1] != 16
    ):
        raise ValueError("Invalid packed sensor shape or type")
    if (
        not np.isfinite(data).all()
        or np.any(data[:, 15] != np.floor(data[:, 15]))
        or np.any((data[:, 15] < 0) | (data[:, 15] > 15))
    ):
        raise ValueError("Nonfinite packed value or invalid presence mask")
    if (
        not isinstance(references, np.ndarray)
        or references.dtype != np.float64
        or references.ndim != 2
        or references.shape[1] != 2
        or not np.isfinite(references).all()
    ):
        raise ValueError("Invalid packed reference shape or values")
    samples = []
    for row in data:
        mask = int(row[15])
        samples.append(
            SensorSample(
                float(row[0]),
                tuple(row[1:4]),
                tuple(row[4:7]) if mask & 1 else None,
                tuple(row[7:10]) if mask & 2 else None,
                float(row[10]),
                tuple(row[11:14]) if mask & 4 else None,
                float(row[14]) if mask & 8 else None,
            )
        )
    return tuple(samples), tuple((float(t), float(yaw)) for t, yaw in references)
