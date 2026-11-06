"""Single-flight proposal process. Inputs contain only an observed map and references."""

import hashlib
import math
import multiprocessing
import pickle
import time
from concurrent.futures import ProcessPoolExecutor
from concurrent.futures.process import BrokenProcessPool
from copy import copy
from functools import lru_cache

import numpy as np

from navigation.batched_view_map import BatchedViewObservedMap
from navigation.curve_certificate import (
    CurveSegment,
    brake_family,
    family_bounds,
    make_curve,
    norm_bound,
)
from navigation.curve_runway_limited import split_runway_proof
from navigation.planner import PlanningRejected, plan_path

MODEL = "OBSERVED_FUTURE_JOIN_PROCESS_V1"
_SPAN_CERTIFIERS = None
MAP_FIELDS = (
    "cells",
    "views",
    "revision",
    "spheres",
    "boxes",
    "_columns",
    "certified_capsules",
    "scan_views",
    "bootstrap_proof",
    "initial_prior_center",
)
PROTOCOL_FIELDS = (
    "sensor",
    "navigation",
    "mapping",
    "world_min_enu_m",
    "world_max_enu_m",
    "body_envelope_radius_m",
    "minimum_surface_clearance_m",
    "tracking_budget_m",
    "braking_reserve_m",
    "planner",
    "gates",
)


def capture_map(space, protocol):
    document = {
        "protocol": {key: protocol[key] for key in PROTOCOL_FIELDS},
        "fields": {key: getattr(space, key) for key in MAP_FIELDS},
    }
    if any(view.source != "ESTIMATED" for view in space.evidence_views):
        raise ValueError("Worker snapshots require estimated observation poses")
    if any(not box.id.startswith("observed:") for box in space.boxes):
        raise ValueError("Worker snapshots prohibit truth obstacle boxes")
    return pickle.dumps(document, protocol=5)


def restore_map(data):
    document = pickle.loads(
        data
    )  # Internal, locally-created process message; never a network input.
    if set(document) != {"protocol", "fields"} or set(document["protocol"]) != set(PROTOCOL_FIELDS):
        raise ValueError("Invalid observed-map snapshot")
    if set(document["fields"]) != set(MAP_FIELDS):
        raise ValueError("Invalid observed-map fields")
    space = copy(_map_template(pickle.dumps(document["protocol"], protocol=5)))
    for key, value in document["fields"].items():
        setattr(space, key, value)
    return space


def seal_protocol(protocol):
    return pickle.dumps({key: protocol[key] for key in PROTOCOL_FIELDS}, protocol=5)


@lru_cache(maxsize=4)
def _map_template(protocol_bytes):
    space = BatchedViewObservedMap(pickle.loads(protocol_bytes))
    for key in ("ul", "uh", "vl", "vh", "rays"):
        getattr(space, key).setflags(write=False)
    return space


def ping():
    return MODEL


def initialize_worker(parallel_spans, warm_protocol):
    global _SPAN_CERTIFIERS
    if warm_protocol is not None:
        _map_template(warm_protocol)
    if parallel_spans:
        from navigation.async_curve_spans import SpanCertifiers

        _SPAN_CERTIFIERS = SpanCertifiers(warm_protocol=warm_protocol)


def close_worker():
    global _SPAN_CERTIFIERS
    if _SPAN_CERTIFIERS is not None:
        _SPAN_CERTIFIERS.close()
        _SPAN_CERTIFIERS = None


def solve_message(data):
    return solve(pickle.loads(data))


def solve(request):
    identity = {
        key: request[key] for key in ("request_id", "snapshot_sha256", "prior_sha256", "join_s")
    }
    started = time.perf_counter()
    if request.get("test_delay_s", 0):
        time.sleep(request["test_delay_s"])
    deadline = request["deadline_wall"]

    def reject(reason):
        return {
            **identity,
            "accepted": False,
            "reason": reason,
            "worker_wall_s": time.perf_counter() - started,
        }

    if time.perf_counter() >= deadline:
        return reject("WORKER_DEADLINE")
    if hashlib.sha256(request["map_bytes"]).hexdigest() != request["snapshot_sha256"]:
        return reject("SNAPSHOT_IDENTITY")
    space = restore_map(request["map_bytes"])
    previous = CurveSegment(**request["previous"])
    reference = previous.evaluate(request["join_s"])
    target = np.array(request["target"])
    distance = float(np.linalg.norm(target - reference.position_ref_world_m))
    if (
        distance > request["maximum_lookahead_m"]
        or (target - reference.position_ref_world_m) @ reference.velocity_ref_world_mps <= 0
    ):
        return reject("FUTURE_TARGET")
    try:
        route = plan_path(
            space,
            previous.end_m,
            target,
            {
                **request["planner"],
                "timeout_s": max(0.0, deadline - time.perf_counter()),
            },
        )
    except PlanningRejected as error:
        return reject("ROUTE_" + error.reason)
    if len(route["points_enu_m"]) != 2:
        return reject("DIRECT_ROUTE_REQUIRED")
    limits = request["limits"]
    first = math.ceil(max(1.0, distance / limits["speed_mps"]) / 0.25)
    for tick in range(first, first + request["duration_trials"]):
        if time.perf_counter() >= deadline:
            return reject("WORKER_DEADLINE")
        curve = make_curve(reference, request["join_s"], target, tick * 0.25)
        if any(
            np.linalg.norm(curve.derivative_controls(order)[[0, -1]], axis=1).max()
            > limits[key] + 1e-10
            for order, key in enumerate(("speed_mps", "acceleration_mps2", "jerk_mps3"), 1)
        ):
            continue
        motion = curve.motion_bounds()
        if any(motion[key] > limits[key] for key in limits):
            continue
        net = brake_family(curve, request["stop_s"])
        braking = family_bounds(net, request["stop_s"])
        if all(braking[key] <= limits[key] for key in limits):
            break
    else:
        return reject("DYNAMIC_BOUND")
    stop_bound = norm_bound(net - curve.controls[:, None, :], (3, 3))
    if stop_bound + 2 * request["tracking_budget_m"] > request["stop_distance_m"]:
        return reject("STOP_DISTANCE")
    arguments = (
        curve,
        request["stop_s"],
        limits,
        request["certificate_depth"],
        request["split_depth"],
        deadline,
    )
    proof = (
        split_runway_proof(space, *arguments)
        if _SPAN_CERTIFIERS is None
        else _SPAN_CERTIFIERS.proof(
            request["map_bytes"], *arguments, motion_bounds=motion, braking_bounds=braking
        )
    )
    if not proof["accepted"] or time.perf_counter() >= deadline:
        return reject("PROOF_" + proof["reason"])
    return {
        **identity,
        "accepted": True,
        "reason": "CERTIFIED",
        "proof": proof,
        "path": route["lattice_path_enu_m"],
        "stop_bound_m": stop_bound,
        "worker_wall_s": time.perf_counter() - started,
    }


class ProposalProcess:
    def __init__(self, *, parallel_spans=False, warm_protocol=None):
        self.pool = ProcessPoolExecutor(
            max_workers=1,
            mp_context=multiprocessing.get_context("spawn"),
            initializer=initialize_worker,
            initargs=(parallel_spans, warm_protocol),
        )
        self.closed = False
        try:
            # Initialization precedes the formal plant clock. Never wait on a plan in control().
            if self.pool.submit(ping).result(timeout=30) != MODEL:
                raise RuntimeError("Proposal process failed initialization")
        except BaseException:
            self.close()
            raise
        self.future = None

    def submit(self, request):
        if self.future is not None and not self.future.done():
            raise RuntimeError("Only one proposal may be in flight")
        data = request if type(request) is bytes else pickle.dumps(request, protocol=5)
        self.future = self.pool.submit(solve_message, data)
        return self.future

    def close(self):
        if self.closed:
            return
        self.closed = True
        # The queued teardown follows the sole proposal, without blocking the owner.
        try:
            self.pool.submit(close_worker)
        except BrokenProcessPool:
            pass
        finally:
            self.pool.shutdown(wait=False, cancel_futures=False)
