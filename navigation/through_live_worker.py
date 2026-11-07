"""Observed-only moving-main/tail proposals on the existing four warm certifiers."""

import hashlib
import math
import multiprocessing
import pickle
import time
from concurrent.futures import ProcessPoolExecutor
from concurrent.futures.process import BrokenProcessPool

import numpy as np

from navigation.async_curve_spans import SpanCertifiers
from navigation.async_curve_worker import ProposalProcess, _map_template, restore_map
from navigation.curve_certificate import CurveSegment, brake_family, family_bounds, norm_bound
from navigation.planner import PlanningRejected, plan_path
from navigation.through_curve import MODEL as CERTIFICATE_MODEL
from navigation.through_curve import certificate_digest, make_through_curve, standard_stop_tail

MODEL = "OBSERVED_ASYNC_MOVING_MAIN_AND_TAIL_V1"
_SPANS = None
_TERMINAL = None


def initialize(protocol, terminal):
    global _SPANS, _TERMINAL
    _TERMINAL = tuple(terminal)
    _map_template(protocol)
    _SPANS = SpanCertifiers(warm_protocol=protocol)


def ping():
    return MODEL


def close_worker():
    global _SPANS
    if _SPANS is not None:
        _SPANS.close()
        _SPANS = None


def solve_message(data):
    return solve(pickle.loads(data))


def solve(request, *, paired_spans=False):
    identity = {key: request[key] for key in
                ("request_id", "snapshot_sha256", "prior_sha256", "join_s")}
    started = time.perf_counter()
    deadline = request["deadline_wall"]

    def reject(reason):
        return {**identity, "accepted": False, "reason": reason,
                "worker_wall_s": time.perf_counter() - started}

    if request.get("test_delay_s", 0):
        time.sleep(request["test_delay_s"])
    if time.perf_counter() >= deadline:
        return reject("WORKER_DEADLINE")
    if hashlib.sha256(request["map_bytes"]).hexdigest() != request["snapshot_sha256"]:
        return reject("SNAPSHOT_IDENTITY")
    space = restore_map(request["map_bytes"])
    previous = CurveSegment(**request["previous"])
    reference = previous.evaluate(request["join_s"])
    target = np.array(request["target"])
    distance = float(np.linalg.norm(target - reference.position_ref_world_m))
    if (distance > request["maximum_lookahead_m"]
            or (target - reference.position_ref_world_m) @ reference.velocity_ref_world_mps <= 0):
        return reject("FUTURE_TARGET")
    try:
        route = plan_path(space, previous.end_m, target,
                          {**request["planner"],
                           "timeout_s": max(0., deadline-time.perf_counter())})
    except PlanningRejected as error:
        return reject("ROUTE_" + error.reason)
    if len(route["points_enu_m"]) != 2:
        return reject("DIRECT_ROUTE_REQUIRED")
    limits = request["limits"]
    first = math.ceil(max(1., distance / limits["speed_mps"]) / .25)
    bounds = None
    for tick in range(first, first + request["duration_trials"]):
        if time.perf_counter() >= deadline:
            return reject("WORKER_DEADLINE")
        curve = make_through_curve(reference, request["join_s"], target, tick * .25,
                                   request.get("terminal_velocity_mps", _TERMINAL))
        if any(np.linalg.norm(curve.derivative_controls(order)[[0, -1]], axis=1).max()
               > limits[key] + 1e-10 for order, key in enumerate(
                   ("speed_mps", "acceleration_mps2", "jerk_mps3"), 1)):
            continue
        main_motion = curve.motion_bounds()
        if any(main_motion[key] > limits[key] for key in limits):
            continue
        tail = standard_stop_tail(curve, request["stop_s"])
        bounds = []
        for segment in (curve, tail):
            net = brake_family(segment, request["stop_s"])
            motion = main_motion if segment is curve else tail.motion_bounds()
            braking = family_bounds(net, request["stop_s"])
            stop_bound = norm_bound(net - segment.controls[:, None, :], (3, 3))
            if (any(max(motion[key], braking[key]) > limits[key] for key in limits)
                    or stop_bound + 2 * request["tracking_budget_m"] > request["stop_distance_m"]):
                break
            bounds.append((motion, braking, stop_bound))
        if len(bounds) == 2:
            break
    else:
        return reject("MAIN_OR_TAIL_DYNAMIC_OR_DISTANCE_BOUND")
    proofs = {}
    paired = (_SPANS.proof_pair(
        request["map_bytes"], (curve, tail), request["stop_s"], limits,
        request["certificate_depth"], request["split_depth"], deadline, bounds=bounds)
        if paired_spans else None)
    for index, (name, segment, (motion, braking, _)) in enumerate(zip(
            ("main", "tail"), (curve, tail), bounds, strict=True)):
        proof = paired[index] if paired is not None else _SPANS.proof(
                             request["map_bytes"], segment, request["stop_s"], limits,
                             request["certificate_depth"], request["split_depth"], deadline,
                             motion_bounds=motion, braking_bounds=braking)
        proofs[name] = proof
        if not proof["accepted"] or time.perf_counter() >= deadline:
            return reject(name.upper() + "_PROOF_" + proof["reason"])
    certificate = {
        "model": CERTIFICATE_MODEL, "accepted": True,
        "reason": "MAIN_AND_TAIL_FULL_VOLUME_COVERED",
        "scope": "COMPONENT_ONLY_NOT_RUNTIME_CUTOVER_OR_FLIGHT_ACCEPTANCE",
        "limits": limits, "tracking_budget_m": request["tracking_budget_m"],
        "stop_distance_m": request["stop_distance_m"], "stop_duration_s": request["stop_s"],
        "split_depth": request["split_depth"], "spatial_depth": request["certificate_depth"],
        "main_controls_enu_m": curve.controls.tolist(),
        "tail_controls_enu_m": tail.controls.tolist(),
        "main_start_s": curve.start_s, "main_duration_s": curve.duration_s,
        "tail_start_s": tail.start_s, "tail_duration_s": tail.duration_s,
        "proofs": proofs,
        "reference_stop_displacement_bounds_m": dict(zip(("main", "tail"),
                                                         [b[2] for b in bounds], strict=True)),
        "combined_control_polygon_m": float(sum(
            np.linalg.norm(np.diff(c.controls, axis=0), axis=1).sum() for c in (curve, tail))),
    }
    certificate["certificate_sha256"] = certificate_digest(certificate)
    if time.perf_counter() >= deadline:
        return reject("WORKER_DEADLINE")
    return {**identity, "accepted": True, "reason": "CERTIFIED_MAIN_AND_TAIL",
            "proof": proofs["main"], "bundle": certificate,
            "path": route["lattice_path_enu_m"], "stop_bound_m": bounds[0][2],
            "worker_wall_s": time.perf_counter() - started}


class ThroughProposalProcess(ProposalProcess):
    def __init__(self, *, warm_protocol, terminal_velocity):
        self.pool = ProcessPoolExecutor(max_workers=1,
                                        mp_context=multiprocessing.get_context("spawn"),
                                        initializer=initialize,
                                        initargs=(warm_protocol, terminal_velocity))
        self.closed, self.future = False, None
        try:
            assert self.pool.submit(ping).result(timeout=30) == MODEL
        except BaseException:
            self.close()
            raise

    def submit(self, request):
        if self.future is not None and not self.future.done():
            raise RuntimeError("Only one main/tail proposal may be in flight")
        self.future = self.pool.submit(solve_message, request)
        return self.future

    def close(self):
        if self.closed:
            return
        self.closed = True
        try:
            self.pool.submit(close_worker)
        except BrokenProcessPool:
            pass
        finally:
            self.pool.shutdown(wait=False, cancel_futures=False)
