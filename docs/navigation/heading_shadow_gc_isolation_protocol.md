# GC process-boundary study v1

Declared 2026-10-30 before three ordered single-attempt arms and a physical pair.
This is a new placement experiment, not a retry or replacement of the failed
ten-minute same-process stress run. GC remains enabled with original thresholds.

Add optional PROCESS_HEADING_SHADOW_JSONL_V1 logging. The actor makes a protocol-5
pickle snapshot (at most 65536 bytes), then performs nonwaiting submission through
64 outstanding slots. A sender thread sends immutable frames through a one-way
pipe; one owned process reconstructs records, JSON-encodes, writes and flushes
both traces in sequence. Per-record serialization/snapshot cost remains in the
actor and is included in complete callback timings. Stream health and all actual
estimation/control remain in their current process. This does not isolate GC
created by primary estimation, actor code or unrelated threads in that process.

Outstanding capacity includes in-flight and unacknowledged records, enforced by
a semaphore released only after child write/flush. Overflow, dead child, sender
or serialization error makes the shadow unavailable, without a primary exception
or fallback. Payloads are private trusted records, not external pickle inputs.
Trace flush now means health check, not synchronous durability. At shutdown a
sequenced end marker drains the logger within 0.5 seconds; fallback termination
is bounded and reports NOT_DRAINED. Acceptance requires complete acknowledged
logs, both owned threads/processes reaped, and close <=2 seconds.

Three fresh spawned parent processes each run 180 wall-paced seconds of the
same 200 Hz seeded synthetic algebra stream, one real matrix worker, 20 Hz
position/primary aids, 5 Hz reference and normal JSONL logs:

1. Inline JSON logging, cyclic allocation pressure in an actor-process thread.
2. Process JSON logging, identical pressure still in the actor process.
3. Process JSON logging, pressure in the logger process (intended isolation).

All use the explicit position/IMU-seed monitor. Require every accepted result to
be NO_CHANGE_EVIDENCE and at least 20 usable returns, rather than counting local
refusals as usable. Reference epoch changes at 160 s; failure must latch then,
with no subsequent acceptance. Old conclusions must expire. Raw input bytes and
independent reference log bytes must match across all three arms.

Pressure is diagnostic only, outside production modules: from 20 to 160 seconds,
absolute 50 ms ticks allocate 128 self cycles and retain a deque capped at 16384
cycles. Evicted cycles become garbage for natural collection. This bounded live
cache represents noncritical retained object activity and differs explicitly
from the old unretained-cycle workload. Require >=2500 batches (nominal 2800),
cache reaches its cap, and at least one natural generation-2 collection in each
arm's pressure-owning process. No explicit collect/freeze/disable/retuning.
The cap bounds live retention, not all as-yet-uncollected garbage. Capture bounded
GC intervals in actor and, for arm 3, logger (20000 slots); overflow fails.

Measure the whole source/health/snapshot/observer/log submission callback in the
actor, including the sender's GIL competition when it overlaps. Generation,
pacing, raw trace writing/digest and telemetry remain outside callback timing;
report release lateness separately, without dropping/rebasing samples. Retain
all maxima, p50/p99, counts >5 ms, phase timing and overlaps with parent GC.
No thread CPU attribution is made from the coarse Windows thread timer.

Sample working set and private commit every 5 s. From the 30 s sample (after live
cache warmup), growth limits are 32/32 MiB actor, 128/128 MiB matrix worker and
64/64 MiB logger. Sampling/caching headroom is not leak freedom; do not sum shared
working sets as unique memory. All memory handles and load threads must close.

After the three arms, run exactly two original 26.6 s physical cases: no-shadow
baseline and V3 async monitor with process logging. For this physical pair keep
the established legacy monitor initialization, not the new excited-motion seed.
Require original estimator/covariance/plant gates and expected shadow evidence,
complete logger drain, the historical nominal state hash, and byte identity of
CSV/control/estimation/heading-perturbation files between the pair. This validates
the new logging connection; it does not validate new initialization in flight.

Report the same 5 ms finite callback target for every arm. The study's positive
placement target requires every arm-3 callback and the monitored physical
callback <=5 ms. Arms 1/2 are explicit boundary controls; their misses stay
visible and do not become passes merely because arm 3 meets its target. Overall
study success additionally requires all functional/resource/source checks and
the physical pair. Neither study success nor failure means all same-process GC
is solved, hard realtime, new forest autonomy, or original long-stress acceptance.
There is one attempt per arm/case, source/config/tests frozen before all work,
no post-result target changes or retries. Keep all earlier campaigns unchanged.

The process boundary and pipe/serialization choices follow primary
[Python multiprocessing documentation](https://docs.python.org/3.11/library/multiprocessing.html);
collector observation follows [Python GC documentation](https://docs.python.org/3.11/library/gc.html).
