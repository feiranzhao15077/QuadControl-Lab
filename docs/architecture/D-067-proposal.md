# D-067 Observation Field Validity

| Field | Value |
| --- | --- |
| **Status** | Draft Pending Review |
| **Phase** | Phase 6-6-4-c contract correction |
| **Decision type** | Observation contract extension |
| **Implementation scope** | Contract and adapter semantics only |
| **Estimator implementation** | Not authorized |

## 🧭 1. Context

D-064 kept `ControllerObservation.state` structurally compatible with the frozen
`core.state.QuadState`. That preserves the existing controller boundary, but a minimal
attitude estimator cannot produce position and velocity. Treating those missing fields as
a complete observation would either require truth access or create fake zero-filled
state.

The conflict is:

```mermaid
flowchart LR
    accTitle: Observation Validity Gap
    accDescr: A full QuadState carrier is required for compatibility, while an attitude estimator provides only attitude and angular velocity.

    estimator[Attitude estimator] --> attitude[Attitude valid]
    estimator --> rate[Angular velocity valid]
    estimator -.-> position[Position unavailable]
    estimator -.-> velocity[Velocity unavailable]
    attitude --> carrier[QuadState carrier]
    rate --> carrier
    position -.-> carrier
    velocity -.-> carrier

    classDef valid fill:#dcfce7,stroke:#16a34a,stroke-width:2px,color:#14532d
    classDef invalid fill:#fee2e2,stroke:#dc2626,stroke-width:2px,color:#7f1d1d
    classDef carrier fill:#ede9fe,stroke:#7c3aed,stroke-width:2px,color:#3b0764

    class attitude,rate valid
    class position,velocity invalid
    class carrier carrier
```

## 🔒 2. Proposed decision

Keep the unified carrier:

```python
ControllerObservation.state: QuadState
```

Add an immutable field-level validity contract:

```python
ObservationValidity(
    position=FieldValidity.VALID | INVALID,
    velocity=FieldValidity.VALID | INVALID,
    attitude=FieldValidity.VALID | INVALID,
    angular_velocity=FieldValidity.VALID | INVALID,
)
```

`ControllerObservation.validity` remains the aggregate boolean used by the existing V1
runner. It is `True` only when all four fields are valid. A partial observation must use
`validity=False` and carry the precise `field_validity` values.

This preserves the existing IDEAL_BENCHMARK path while allowing future providers to
declare partial estimates without changing `QuadState` or fabricating state semantics.

### 2.1 Field semantics

| Field | `VALID` means | `INVALID` means |
| --- | --- | --- |
| `position` | Current provider supplies an estimated position | No position estimate is available |
| `velocity` | Current provider supplies an estimated velocity | No velocity estimate is available |
| `attitude` | Current provider supplies an estimated quaternion | Attitude is unavailable or unusable |
| `angular_velocity` | Current provider supplies an estimated body rate | Body rate is unavailable or unusable |

The numeric `QuadState` carrier values for fields marked `INVALID` have no observation
semantics. They are not estimates, and consumers must not use them.

## 🧱 3. Why `QuadState` remains the carrier

Keeping `QuadState` as the structural carrier has four benefits:

- the frozen quaternion, frame, shape, and immutability rules remain centralized;
- existing controller-facing APIs do not acquire a second state container;
- full-state providers and the existing benchmark remain unchanged;
- field availability becomes explicit metadata instead of an overloaded sentinel value.

This decision does **not** mean that a partial provider has produced a complete state.
`ControllerObservation.state` and plant truth remain different semantic objects, as
required by D-064.

## 🚫 4. Prohibited representations

The contract forbids:

- copying position or velocity from plant truth into an estimated observation;
- filling unavailable fields with zero and marking them valid;
- reusing an old field without an explicit validity and freshness policy;
- automatically switching an `ESTIMATED` observation to `IDEAL_BENCHMARK`;
- making the adapter infer validity from numeric values;
- using a partial state as a complete `ControllerPipeline` input.

The adapter exposes `controller_state` only when aggregate validity is true and every
field is `VALID`. For a partial observation it preserves metadata and returns no state
for the controller boundary. No field is completed by the adapter.

## 🔗 5. Provider contract impact

`ObservationProviderProtocol.update()` continues to return:

```text
ControllerObservation | None
```

The allowed meanings are now:

| Result | Meaning |
| --- | --- |
| `None` | No observation payload exists yet, typically during initialization |
| Full observation | `validity=True`; all field-validity values are `VALID` |
| Partial observation | `validity=False`; at least one field is `INVALID` and no controller state may be exposed |
| Invalid observation | `validity=False`; provider declares the available payload unusable |

The provider still owns measurement-to-observation transformation, may retain private
estimator state, and must not read truth or call a controller. It must not use field
validity as a fallback mechanism.

## 🧩 6. Adapter boundary

The source-neutral adapter now performs only contract-preserving validation:

```mermaid
flowchart LR
    accTitle: Field Validity Adapter Boundary
    accDescr: The adapter preserves source, timestamp, aggregate validity, and field validity, and exposes a controller state only for a complete observation.

    observation[ControllerObservation<br/>state + field_validity] --> adapter[ObservationAdapter]
    adapter --> metadata[Source + timestamp + validity<br/>preserved]
    adapter --> complete{All fields valid?}
    complete -->|yes| controller_state[QuadState for controller]
    complete -->|no| no_state[controller_state = None]

    classDef contract fill:#ede9fe,stroke:#7c3aed,stroke-width:2px,color:#3b0764
    classDef decision fill:#fef9c3,stroke:#ca8a04,stroke-width:2px,color:#713f12
    classDef output fill:#dbeafe,stroke:#2563eb,stroke-width:2px,color:#1e3a5f

    class observation,metadata contract
    class adapter,complete decision
    class controller_state,no_state output
```

The adapter does not:

- read plant truth;
- inspect sensor internals;
- fill invalid fields;
- select an observation source;
- call `ControllerPipeline`;
- calculate stale age or thresholds.

## 🧪 7. Compatibility rules

Existing full observations constructed with `validity=True` and no explicit field
validity normalize to all fields `VALID`. Existing invalid observations constructed with
`validity=False` normalize to all fields `INVALID`. This preserves the V1 benchmark and
legacy contract call sites while making the new field semantics explicit.

Any caller that supplies `field_validity` must satisfy:

```text
validity == field_validity.is_complete
```

Therefore a partial attitude observation cannot accidentally pass as a complete state.
`IDEAL_BENCHMARK` continues to use all fields valid and remains explicitly traceable by
its source value. `ESTIMATED` does not automatically inherit benchmark behavior.

## 📋 8. Verification requirements

The contract tests must demonstrate:

- full observation behavior is unchanged;
- partial field validity is preserved immutably;
- invalid fields never reach `controller_state`;
- aggregate `validity=True` cannot hide invalid fields;
- zero carrier values do not make a partial observation ready;
- `IDEAL_BENCHMARK` remains full and source-traceable;
- `ESTIMATED` remains source-distinct and never falls back;
- observation and adapter modules do not import simulation or controllers.

These tests prove contract and provenance behavior only. They do not authorize an
estimator, controller connection, or sensor-feedback experiment.

## ⚠️ 9. Consequences and deferred decisions

### Positive consequences

- Attitude-only and future velocity/position providers can report explicit availability.
- Existing `QuadState` and V1 benchmark interfaces remain structurally compatible.
- Invalid numeric carrier values cannot silently cross the controller boundary.
- Observation provenance remains independent from field validity.

### Deferred decisions

- whether an attitude-specific controller boundary should later consume partial state;
- how a future estimator obtains position and velocity;
- stale policy for individual fields;
- controller action for partial or invalid observations;
- estimator implementation and bias/covariance reporting.

## 🛑 10. Status and scope gate

**D-067 status: Draft Pending Review.**

This proposal authorizes only the observation contract extension and its tests. It does
not authorize:

- `estimation/**` implementation;
- EKF or any estimator;
- controller modification or connection;
- simulation or baseline changes;
- truth fallback;
- zero-filled state acceptance;
- Phase 6-6-4-d.
