# Declared isolated-workload ten-minute endurance v1

Declared 2026-10-30 before one formal 600-second wall-paced attempt. No production
runtime change from the preceding conditional GC process-boundary study.

Scope: one normal shadow actor, the position/IMU-seed monitor, V3 numeric raw ring,
one real matrix worker, and one bounded JSONL process. Noncritical cyclic-cache
pressure runs in that logger process. It does NOT run in the actor process.
This is a new declared placement configuration, not a retry of the original
two-observer, same-process-thread pressure campaign. Its failure stays unchanged.
No new physical flight, main estimator/control timing or hard-real-time claim.

Use the exact seeded synthetic record from the original ten-minute campaign:
120001 packets at 200 Hz including 0 and 600 s, 20 Hz position/primary aids,
5 Hz independent reference, primary nominal and reference epoch change at 540 s.
The generated canonical raw packet bytes and reference JSONL bytes must reproduce
their retained files' hashes. This is reused input, not a new independent seed.

Use the existing pressure class and absolute tick scheduler: active 20–540 s,
128 self cycles per 50 ms tick, live cache capped at 16384 cycles. Require
>=10000 batches (nominal 10400), full cache, a reaped load thread, unchanged GC
configuration, bounded GC capture and at least one natural logger generation-2
collection. No explicit collect, disable, freeze or threshold tuning. Actor GC
remains enabled and is observed separately; its absence is not an invariant.

Require every nominal window end 20,25,...,535 s to return exactly once and be
available NO_CHANGE_EVIDENCE (104 windows). Reject counting local-model refusals
as usable. Every such conclusion must expire under the original four-second
age budget. Keep the ten-second worker wall budget. At 540 s source failure
must latch, and no later worker result may restore availability.

Require the unchanged raw ring/task bounds (4001 rows, zero retained parent
SensorSample objects, <=1 running/<=1 pending), correct owned worker/window/
epoch/generation/age identities and alarm-only authority. Require complete
asynchronous logs: parsed reference plus shadow record count equals both logger
submitted and acknowledged-written totals, logger drains, and all owned sender,
load/receiver threads and processes are reaped. Each close remains <=2 seconds.
The 64 outstanding record / 65536-byte limits and 0.5-second graceful close are
unchanged. Snapshots/transport remain part of actor callback timing.

Sample working set and private commit every five seconds (121 samples). From
the 120 s sample onward, peak growth limits remain actor 32/32 MiB, matrix worker
128/128 MiB and logger 64/64 MiB. Report absolute baseline values too; sampled
headroom is not leak freedom or an instantaneous peak guarantee.

The finite timing target requires every complete shadow callback <=5 ms over
all 120001 calls. Retain full numeric timing, p50/p99/max, >5 ms counts by phase,
actor/logger GC intervals, source and log events. Release lateness is reported
separately with its >5 ms count; no timestamp rebasing, dropped packets or claim
of full control-loop timing. Source generation, raw-file writing/digest, pacing
and telemetry remain outside this callback timer, as in the prior study.

Freeze source/config/protocol/selected tests before the one attempt. Preserve
all outcomes, including failures, and do not alter thresholds or rerun for a
better peak. No additional physical tests are needed for unchanged production
code: retain the previous physical logging/base pair as historical evidence,
not a new physical acceptance. Earlier unit coverage is not counted as newly
rerun; current tests exercise strict audit rejection for missing, duplicated or
unavailable results and incomplete logs. A pass is limited to this isolated
configuration and finite reused record; same-process primary GC is unresolved.
