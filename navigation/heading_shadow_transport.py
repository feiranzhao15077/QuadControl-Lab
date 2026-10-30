"""Fixed-size numeric ring and lossless cross-process sensor snapshot codec."""

import numpy as np

from navigation.heading_observability import SensorSample

PACKED_MODEL = "ASYNC_HEADING_SHADOW_PACKED_V2"


class NumericWindow:
    """One bounded ring. Snapshots always own their buffer before submission."""

    def __init__(self, capacity):
        if type(capacity) is not int or capacity < 4:
            raise ValueError("Numeric sensor ring requires at least four slots")
        self.data = np.empty((capacity, 16), dtype=np.float64)
        self.next = self.count = 0

    def append(self, sample):
        row = self.data[self.next]
        row[0] = sample.time_s
        row[1:4] = sample.force
        row[10] = sample.interval_s
        mask = 0
        for bit, section, value in (
            (1, slice(4, 7), sample.delta_velocity),
            (2, slice(7, 10), sample.delta_angle),
            (4, slice(11, 14), sample.position),
        ):
            row[section] = value if value is not None else 0.0
            if value is not None:
                mask |= bit
        row[14] = sample.heading if sample.heading is not None else 0.0
        if sample.heading is not None:
            mask |= 8
        row[15] = mask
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
