"""Four independent observed-only certifiers; no physical state or clock ownership."""

import hashlib
import json
import multiprocessing
import os
import time
from concurrent.futures import ProcessPoolExecutor, TimeoutError

import numpy as np

from navigation.curve_certificate import (
    brake_family,
    certify_family,
    family_bounds,
    norm_bound,
    split_axis,
)
from navigation.runtime_curve import PreparedCurve

MODEL = "FOUR_PREWARMED_SPAN_CERTIFIERS_V1"


def initialize_span(ready, warm_protocol):
    # Cold numerical initialization is paid before the formal plant starts.
    norm_bound(np.zeros((6, 6, 3)), (3, 3))
    if warm_protocol is not None:
        from navigation.async_curve_worker import _map_template

        _map_template(warm_protocol)
    ready.put(os.getpid())


def warm_span():
    return MODEL


def certify_span(data, start, duration, controls, stop, limits, depth, deadline):
    from navigation.async_curve_worker import restore_map

    space = restore_map(data)
    return certify_family(
        space,
        PreparedCurve(start, duration, controls),
        stop_s=stop,
        limits=limits,
        depth=depth,
        timeout_s=max(0.0, deadline - time.perf_counter()),
    )


class SpanCertifiers:
    def __init__(self, *, warm_protocol=None):
        context = multiprocessing.get_context("spawn")
        ready = context.Queue()
        self.pool = ProcessPoolExecutor(
            max_workers=4,
            mp_context=context,
            initializer=initialize_span,
            initargs=(ready, warm_protocol),
        )
        try:
            futures = [self.pool.submit(warm_span) for _ in range(4)]
            identities = {ready.get(timeout=20) for _ in range(4)}
            assert len(identities) == 4
            assert all(f.result(timeout=20) == MODEL for f in futures)
        except BaseException:
            self.pool.shutdown(wait=False, cancel_futures=True)
            raise
        finally:
            ready.close()

    def close(self):
        self.pool.shutdown(wait=True, cancel_futures=True)

    def proof(
        self,
        data,
        curve,
        stop,
        limits,
        depth,
        split_depth,
        deadline,
        *,
        motion_bounds=None,
        braking_bounds=None,
    ):
        futures, started = self._submit(data, curve, stop, limits, depth, split_depth, deadline)
        return self._collect(futures, started, curve, stop, deadline,
                             motion_bounds=motion_bounds, braking_bounds=braking_bounds)

    def proof_pair(self, data, curves, stop, limits, depth, split_depth, deadline, *, bounds):
        """Queue both four-span families before waiting; same workers, witnesses and order."""
        if len(curves) != 2 or len(bounds) != 2:
            raise ValueError("Expected a main/tail pair")
        jobs = [self._submit(data, curve, stop, limits, depth, split_depth, deadline)
                for curve in curves]
        return [self._collect(futures, started, curve, stop, deadline,
                              motion_bounds=motion, braking_bounds=braking)
                for (futures, started), curve, (motion, braking, _) in
                zip(jobs, curves, bounds, strict=True)]

    def _submit(self, data, curve, stop, limits, depth, split_depth, deadline):
        if split_depth != 2:
            raise ValueError("This execution requires the original four-span partition")
        pieces = [curve.controls]
        for _ in range(split_depth):
            pieces = [half for points in pieces for half in split_axis(points, 0)]
        started = time.perf_counter()
        dt = curve.duration_s / len(pieces)
        futures = [
            self.pool.submit(
                certify_span,
                data,
                curve.start_s + i * dt,
                dt,
                points,
                stop,
                limits,
                depth,
                deadline,
            )
            for i, points in enumerate(pieces)
        ]
        return futures, started

    def _collect(self, futures, started, curve, stop, deadline, *, motion_bounds, braking_bounds):
        proofs = []
        for future in futures:
            try:
                proof = future.result(timeout=max(0.0, deadline - time.perf_counter()))
            except TimeoutError:
                return {"accepted": False, "reason": "SPAN_DEADLINE"}
            if not proof["accepted"]:
                return proof
            proofs.append({key: value for key, value in proof.items() if key != "wall_s"})
        # Same partition, order, bounds, witness hashes and identity as the serial proof.
        composite = {
            **proofs[0],
            "start_s": curve.start_s,
            "duration_s": curve.duration_s,
            "controls_enu_m": curve.controls.tolist(),
            "span_certificates": proofs,
            "motion_bounds": curve.motion_bounds() if motion_bounds is None else motion_bounds,
            "brake_family_bounds": family_bounds(brake_family(curve, stop), stop)
            if braking_bounds is None
            else braking_bounds,
            "center_low_enu_m": np.min([p["center_low_enu_m"] for p in proofs], axis=0).tolist(),
            "center_high_enu_m": np.max([p["center_high_enu_m"] for p in proofs], axis=0).tolist(),
            "checked_cells": sum(p["checked_cells"] for p in proofs),
            "covered_cells": sum(p["covered_cells"] for p in proofs),
        }
        for key in ("witness", "leaf_bounds_sha256", "certificate_sha256"):
            del composite[key]
        composite["certificate_sha256"] = hashlib.sha256(
            json.dumps(
                composite,
                sort_keys=True,
                separators=(",", ":"),
                allow_nan=False,
            ).encode()
        ).hexdigest()
        composite["wall_s"] = time.perf_counter() - started
        return composite
