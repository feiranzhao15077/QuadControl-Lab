"""Optional paired proof dispatch and timing on the existing owned proposal process."""

import pickle
import time

from navigation.through_live_worker import solve


def solve_timed(raw):
    entered = time.perf_counter()
    result = solve(pickle.loads(raw), paired_spans=True)
    result['service_timing'] = {'child_enter_wall': entered,
                                'child_exit_wall': time.perf_counter()}
    return result


def delivered(future):
    # Observation only; this callback never changes the plant, time or navigator.
    future.delivery_wall = time.perf_counter()


class PairedServiceBroker:
    def __init__(self, broker):
        self.broker = broker

    def submit(self, raw):
        previous = self.broker.future
        if previous is not None and not previous.done():
            raise RuntimeError('Only one main/tail proposal may be in flight')
        future = self.broker.pool.submit(solve_timed, raw)
        self.broker.future = future
        future.add_done_callback(delivered)
        return future

    def close(self):
        self.broker.close()
