# Numeric-only shadow allocation protocol, v1

Declared 2026-10-30, before this campaign's profiles and physical trials.

V3 writes validated raw packets directly into the existing 4001-row numeric ring.
It neither constructs parent SensorSample objects nor retains the V2 raw-object deque.
The worker codec, detector, reference, identity/age/source guards, and alarm-only authority remain.
Sparse reference tuples, event dictionaries and owned window copies still allocate.

The fixed-capacity numeric timing recorder replaces per-call retained dictionaries.
It raises on overflow, preserves wall and thread CPU timing, and computes statistics after measurement.
Weak method wrappers avoid cycles through measured owners. GC stays enabled at its existing thresholds;
no explicit collection, freezing, disabling or threshold adjustment is introduced.

Three ordered arms each repeat the same archived 26.6 s raw record exactly five times:

1. V2 packed transport plus numeric timing capture, as a storage control.
2. V3 numeric-only transport plus numeric timing capture, the primary finite target.
3. V3 plus historical object-row timing capture, an instrumentation diagnostic control.

All arms use weak wrappers, sparse bounded GC interval capture, normal logging, and the same owned
30 wall-second delayed worker. They test ingestion/serialization/backpressure, not timely detector fits.
There is no cleanup between repeats to manufacture a favorable heap; incidental GC is recorded.
They run in one parent process in this fixed order, so order/history confounding remains.
Peak/quantile wall time, CPU time, serialization, GC overlap and counts are retained separately.
No claim of causal GC elimination follows from five records or from an overlap alone.

Five physical simulations each run once, with unchanged plant, seeds, physical design and gates:
nominal baseline, V3 nominal, primary-drift baseline, V3 drift, and V3 reference epoch change at 22 s.
Every monitored main CSV, control, estimation and heading-perturbation file must equal its no-monitor
baseline byte for byte. The nominal state hash must reproduce the historical state hash.
Nominal/drift accept fresh expected evidence and expire old conclusions; changed reference latches
unavailable and forbids resurrection. Owned processes and receivers must be reaped.

The primary finite target requires every V3 numeric-capture replay peak and every V3 physical
whole-shadow-callback peak to be <=5 ms. Other arms describe costs, without an additional relative
ratio gate. Every declared profile and physical attempt is retained, including misses and failures;
there are no result-dependent thresholds, discarded runs or physical retries.
Failure of latency leaves functional evidence separately reportable. Neither pass nor failure alters
the prior packed-window target failure or the earlier async 7/8 campaign.

This is a finite local Python/Windows experiment, not hard real-time certification or a new autonomy
capability. The formal Python plant remains the sole physical authority, control uses estimates, and
truth reaches this observer only through the explicit simulated sensor boundary. No automatic
correction, certificate action, controller switch or fault-source identification is authorized.

The runner freezes source/configuration/tests/this protocol in a hashed archive before measurements.
Raw artifacts remain local; a portable result records source/input hashes and all outcomes.
