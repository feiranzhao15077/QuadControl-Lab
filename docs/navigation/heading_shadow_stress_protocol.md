# Ten-minute paced shadow stress protocol v1

Declared 2026-10-30 before the single formal run. No production runtime change.

Run one 600-second wall-paced synthetic sensor record at 200 Hz (120001 packets,
including both endpoints), with aids at 20 Hz and independent reference at 5 Hz.
This is fixed-yaw midpoint sinusoidal sensor algebra with its own declared noise
seed, not a vehicle flight, physical scene, repeated physical trace, estimator or
controller test. Analytical state is used only to generate sensor inputs. Both
observers receive the same data-only packets and the existing reference sensor.
The raw canonical little-endian float64 stream and its hash are retained.

Two V3 observers run concurrently, each with an owned real matrix worker and
normal JSONL writes/flushes. The normal worker has no injected fault; the second
has a 7-second delay before each real computation. Keep the existing 4-second
result age and 10-second wall timeout. The delayed observer must exhibit one
running/one latest pending, at least one replacement/deadline/late refusal, and
zero accepted results. The normal observer must accept at least 40 fits and
expire at least one old conclusion. All detection classifications are retained;
this protocol makes no new sensitivity or false-alarm-rate claim.

Phases: 0–300 seconds normal concurrent operation; 300–540 seconds additionally
run one allocation thread, dropping a batch of 128 self cycles every 50 ms;
540–600 seconds change both reference epochs and keep observing. Require at
least 4000 load batches. Source failure must latch exactly at 540 seconds and no
later result may restore availability. The allocation thread uses ordinary GC;
do not call collect/freeze/disable/set_threshold. It does not hold old batches.

Capture each whole source/logging/observer callback into a preallocated numeric
array, touched before execution. Retain release lateness separately: pacing may
catch up with all original timestamps and never drop/rebase packets. Packet
generation, canonical raw writing/digest, telemetry and pacing are outside that
callback measurement; no full control-loop deadline claim follows from it.
Keep bounded GC interval capture (20000 slots); overflow fails this protocol.
Record wall/callback/GC overlap for the ten largest callbacks per service.
GC overlap indicates coincident intervals, not proof of causation; worker-side
GC is not captured by the parent hook.

Sample parent plus both owned workers every five seconds with GetProcessMemoryInfo,
recording WorkingSetSize and PrivateUsage separately, as documented by
[Microsoft](https://learn.microsoft.com/windows/win32/api/psapi/ns-psapi-process_memory_counters_ex).
Compare the maximum sample from 120 seconds onward to that 120-second baseline.
Limits in metric order are 32/32 MiB for parent working-set/private growth and
128/128 MiB for each worker. These finite headroom limits are a resource guard,
not a proof of leak freedom. Native allocator caching, sampled peaks and the
measurement tool's own allocations remain limitations. Working set includes
shared pages and must not be summed as unique total memory. Close all handles.

Functional gates: full packet count/duration; all 121 telemetry samples; bounded
4001-row raw rings, zero retained SensorSample objects, at most one pending and
one running job; expected source/refusal/expiry behavior; real worker identity,
epochs/generation/window/age; unchanged GC; allocation load exercised; memory
limits; owned workers/receiver/load thread reaped and worker close <=2 seconds.
No functional success overrides a failed latency target.

The finite latency target remains <=5 ms for every whole shadow callback of
both services, including loaded and source-fault phases. Count all misses and
retain maxima/quantiles by phase; late packet release is reported independently.
There is exactly one formal attempt, with source/config/test/protocol archive
hashed before start. No result-dependent threshold changes or retries. Failure
is retained even if a future increment fixes its cause. Earlier campaign outcomes
remain unchanged. Neither a pass nor a failure is hard real-time certification,
new flight acceptance, automatic correction or additional control authority.
