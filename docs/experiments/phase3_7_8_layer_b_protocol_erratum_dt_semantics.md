# Phase 3.7.8 Layer B protocol erratum: diagnostic `dt_s` semantics

_Clarification of the Layer B event-integrity implementation contract; the frozen scientific criteria are unchanged._

---

## 📋 Identity and scope

| Item | Frozen value |
| --- | --- |
| Original protocol commit | `746e297dec4a9644b16af5a8cd88a977d54b9ff9` |
| Erratum identity | `phase3.7.9b2.layer_b_dt_semantics.erratum.v1` |
| Affected diagnostic field | `dt_s` on `INITIALIZE` and `UPDATE` events |
| Nominal sensor/control period | `0.01 s`, unchanged |

This erratum is versioned with its execution commit. The pair of that commit and the original protocol commit identifies the clarification for future replay artifacts; no historical protocol commit or parent artifact is edited.

## 🔍 Observed contract defect

The estimator records `dt_s = current_timestamp - previous_timestamp`. The first Layer B validator instead compared each `UPDATE` value with the floating-point literal `0.01`. In the 0.05 s diagnostic probe, event ordinal 3 recorded `0.009999999999999998`, exactly equal to `0.03 - 0.02`, and was rejected by the literal comparison. Event ordinal 4 likewise recorded `0.010000000000000002`, exactly equal to `0.04 - 0.03`.

The parent full-horizon trajectory comparison had already checked 10,000 rows and 328,049 recursive fields with zero mismatches. This defect concerns validation of a derived diagnostic interval, not parent trajectory equality.

## ✅ Corrected semantic rule

For `INITIALIZE` at t0, `dt_s` is null. For each `UPDATE` event `j > 0`, timestamps must be finite and strictly increasing, and the recorded interval must satisfy exact equality:

```text
event[j].dt_s == event[j].timestamp - event[j-1].timestamp
```

Both runtime event validation and persisted schema validation apply the same rule through one helper. No tolerance, rounding, `isclose`, or alternative interval source is permitted. The event timestamp, sample index, committed-state index, preceding held-input index, event kind, 1,000-event boundary, and nominal `0.01 s` scheduling contract remain unchanged.

## 🚫 Unchanged experimental decisions

The 20-field parent trajectory comparison retains its exact recursive equality rule and parent hashes. No B-1, B-2, or B-3 criterion, scientific threshold, controller/plant/estimator calculation, or success classification is changed. This is a validator implementation clarification made after a directly observed contract mismatch, not a revision of a scientific success criterion.
