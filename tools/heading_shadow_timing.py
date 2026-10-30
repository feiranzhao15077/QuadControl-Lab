"""Timing wrapper that never retains its measured method owner cyclically."""

import weakref


class TimedWeakCall:
    def __init__(self, timed_call, stage, method):
        self.timed_call, self.stage = timed_call, stage
        self.method = weakref.WeakMethod(method)

    def __call__(self, *args):
        method = self.method()
        if method is None:
            raise RuntimeError("Measured method owner has already been released")
        return self.timed_call(self.stage, method, *args)
