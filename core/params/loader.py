"""Parameter loading and validation - implementation of the Phase 1 contract.

SCOPE (Phase 2)
---------------
Implements contract C1-C10 from ``core/params/README.md`` and validation rules
V1-V14 from ``docs/parameter_management.md`` §5. No physics, no dynamics, no
control and no derived quantity lives here (contract C10): this module only turns
a validated mapping into frozen value objects and records provenance.

TWO CLARIFICATIONS APPLIED DURING IMPLEMENTATION (both are explicit, not silent)
-------------------------------------------------------------------------------
CL-1  **Scope of V1.** V1 ("``null`` is a hard error") is enforced for every field
      that the frozen Phase 1 schema types as *required*. Fields typed optional
      (``X | None`` in :mod:`core.params.schema`), such as the control gains or the
      IMU noise model, may legitimately stay ``None`` - "no controller configured
      yet" is the honest representation of Phase 2, and inventing placeholder gains
      would be worse than leaving them absent. Optionality was already frozen in the
      Phase 1 dataclasses, so this needs no reinterpretation of V1.

CL-2  **V11 is made concrete.** The Phase 1 wording ("unit suffix and magnitude
      agree") is not mechanically checkable as written. It is implemented as two
      genuine dimensional/physical self-consistency checks:
        (a) ``kQ / kT`` has the dimension of a length; a value outside
            ``[1e-4, 10] m`` almost certainly means a unit error
            (rad/s vs RPM, N vs kgf, ...).
        (b) the parameter set must describe a vehicle that **can hover**: the hover
            command from ``motor_model.md`` formula M-15 must lie inside the
            configured command bounds, and ``omega_hover`` from formula X-16 must
            lie inside ``[omega_min, omega_max]``. This is the "necessary condition
            for a self-consistent parameter set" required by ``motor_model.md`` §5.2.
      Both are reported as :class:`ParamConsistencyError`.

CL-4  **Control gains are frequencies (schema 2.3.0).** The Phase 3B designs express the
      rate loop in the reference-angular-acceleration form (RC-U4'), so ``kp_rate_*``
      is 1/s and ``ki_rate_*`` is 1/s^2, and the attitude gain ``kp_att_*`` is 1/s
      (AC-7b plus AT-C1). A **zero** proportional or integral gain silently disables a
      loop, which cannot be distinguished from "configured but ineffective", so it is
      rejected; a non-positive value is reported as :class:`ParamValueError`. ``kd_*``
      is dimensionless and only has to be non-negative (a negative value would mean
      negative damping).

CL-5  **Control limits must be meaningful.** ``control.attitude.max_tilt_rad`` has to
      lie in ``(0, pi/2]`` - a tilt bound beyond 90 degrees cannot bound a tilt error -
      and ``max_yaw_rate_radps`` / the integral bound / ``u_max`` must be positive or
      non-negative as appropriate. These bounds catch a unit error (degrees written
      into a ``_rad`` key, or a reciprocal) rather than expressing a tuning opinion.

RULE-VS-FIELD NOTE
------------------
``mixer.saturation_strategy`` / ``mixer.allocator_output`` / ``mixer.allocation_method``
are typed optional in the Phase 1 schema but their values were FROZEN by rulings
D-021/D-022. A ``null`` here would mean "no policy", which contradicts those
rulings, so the loader requires them to be present and to equal the frozen values.

The same reasoning now applies to ``control.rate`` and ``control.attitude``: their
*frozen key sets* come from rulings D-039/D-040/D-043, so an unknown key is rejected
rather than ignored, and the group itself is required (V1) because the Phase 3B
designs exist. ``control.altitude`` / ``control.position`` / ``limits.max_thrust_N``
stay optional until Phase 4 designs them (CL-1).
"""

from __future__ import annotations

import hashlib
import json
import math
from collections.abc import Mapping, Sequence
from pathlib import Path
from typing import Any

import yaml

from core.params.schema import (
    AltitudeControlParams,
    AttitudeControlParams,
    BodyParams,
    ControlLimits,
    ControlParams,
    EnvironmentParams,
    EstimationParams,
    FrameLayout,
    FrameParams,
    Inertia,
    InertiaProducts,
    IntegratorMethod,
    Meta,
    MixerParams,
    MotorParams,
    ParamConsistencyError,
    ParamError,
    ParamMissingError,
    ParamProvenance,
    ParamRangeError,
    ParamStatus,
    ParamUnconfirmedError,
    ParamValidationError,
    ParamValueError,
    PositionControlParams,
    QuadParams,
    RateControlParams,
    RotorSpec,
    SimulationParams,
    SpinDirection,
    Vector3,
)

__all__ = ["ParamLoader"]

_MISSING = object()

#: Frozen value of the derivation method (A is square and full rank).
_FROZEN_ALLOCATION_METHOD = "analytic_inverse"
#: Ruling D-021: global scaling is the only sanctioned saturation strategy.
_FROZEN_SATURATION_STRATEGY = "SA-3"
#: Ruling D-022: the allocator emits n = omega^2, never omega.
_FROZEN_ALLOCATOR_OUTPUT = "n_omega_squared"

#: V14 / SEP-1: physical groups that must never appear in the simulation file.
#: The four ``control.*`` groups are included (Phase 3B-3a): control-design parameters
#: are as much a property of this platform's configuration as mass or inertia, and
#: putting a gain into ``simulation_params.yaml`` is exactly the SEP-1 violation that
#: makes "the model changed" and "the tuning changed" indistinguishable.
_PHYSICAL_GROUPS = frozenset(
    {
        "body",
        "frame",
        "motor",
        "mixer",
        "environment",
        "estimation",
        "control",
        "control.rate",
        "control.attitude",
        "control.altitude",
        "control.position",
        "control.limits",
    }
)
#: V14 / SEP-1: numerical-method keys that must never appear in the physical file.
_NUMERICAL_METHOD_KEYS = frozenset(
    {
        "baseline_id",
        "dt_physics_s",
        "control_rate_hz",
        "duration_s",
        "integrator_method",
        "integrator_fixed_step",
        "renormalise_quaternion",
        "quaternion_norm_warn_threshold",
        "float_dtype",
        "random_seed",
        "forbid_wall_clock",
        "log_rate_hz",
        "log_fields",
    }
)

#: V11(a): kQ/kT is a length. Wide bounds, chosen only to catch unit errors.
_TORQUE_TO_THRUST_RATIO_M_BOUNDS = (1e-4, 10.0)


def _is_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool)


class _GroupReader:
    """Reads one YAML group, recording violations instead of raising at once."""

    def __init__(self, name: str, data: Any, violations: list[ParamError]) -> None:
        self.name = name
        self.violations = violations
        self._data: Mapping[str, Any] | None = None
        if isinstance(data, Mapping):
            self._data = data
        else:
            self.violations.append(
                ParamMissingError("group is missing or not a mapping", key_path=name)
            )

    # -- primitives ---------------------------------------------------------
    def raw(self, key: str) -> Any:
        """Look up ``key``, traversing dotted paths into nested mappings."""
        if self._data is None:
            return _MISSING
        node: Any = self._data
        for part in key.split("."):
            if not isinstance(node, Mapping) or part not in node:
                return _MISSING
            node = node[part]
        return node

    def _absent(self, key: str, rule: str, detail: str = "missing or null") -> None:
        self.violations.append(
            ParamMissingError(f"{detail} ({rule})", key_path=f"{self.name}.{key}")
        )

    def num(self, key: str, *, optional: bool = False, rule: str = "V1") -> float | None:
        value = self.raw(key)
        if value is _MISSING or value is None:
            if not optional:
                self._absent(key, rule)
            return None
        if not _is_number(value):
            self.violations.append(
                ParamValueError(
                    f"expected a number, got {type(value).__name__} ({rule})",
                    key_path=f"{self.name}.{key}",
                )
            )
            return None
        number = float(value)
        if not math.isfinite(number):
            self.violations.append(
                ParamValueError("value is not finite (V3)", key_path=f"{self.name}.{key}")
            )
            return None
        return number

    def integer(self, key: str, *, optional: bool = False, rule: str = "V1") -> int | None:
        number = self.num(key, optional=optional, rule=rule)
        if number is None:
            return None
        if float(number).is_integer() is False:
            self.violations.append(
                ParamValueError(
                    f"expected an integer, got {number!r} ({rule})",
                    key_path=f"{self.name}.{key}",
                )
            )
            return None
        return int(number)

    def text(self, key: str, *, optional: bool = False, rule: str = "V1") -> str | None:
        value = self.raw(key)
        if value is _MISSING or value is None:
            if not optional:
                self._absent(key, rule)
            return None
        if not isinstance(value, str):
            self.violations.append(
                ParamValueError(
                    f"expected a string, got {type(value).__name__} ({rule})",
                    key_path=f"{self.name}.{key}",
                )
            )
            return None
        return value

    def flag(self, key: str, *, optional: bool = False, rule: str = "V1") -> bool | None:
        value = self.raw(key)
        if value is _MISSING or value is None:
            if not optional:
                self._absent(key, rule)
            return None
        if not isinstance(value, bool):
            self.violations.append(
                ParamValueError(
                    f"expected a boolean, got {type(value).__name__} ({rule})",
                    key_path=f"{self.name}.{key}",
                )
            )
            return None
        return value

    def vec3(self, key: str, *, optional: bool = False, rule: str = "V1") -> Vector3 | None:
        value = self.raw(key)
        if value is _MISSING or value is None:
            if not optional:
                self._absent(key, rule)
            return None
        if not isinstance(value, Mapping):
            self.violations.append(
                ParamValueError(
                    f"expected a mapping with x/y/z, got {type(value).__name__} ({rule})",
                    key_path=f"{self.name}.{key}",
                )
            )
            return None
        components: dict[str, float] = {}
        for axis in ("x", "y", "z"):
            number = self.num(f"{key}.{axis}", optional=optional, rule=rule)
            if number is None:
                return None
            components[axis] = number
        return Vector3(**components)

    def items(self, key: str, *, rule: str = "V1") -> list[Any] | None:
        value = self.raw(key)
        if value is _MISSING or value is None:
            self._absent(key, rule)
            return None
        if isinstance(value, str) or not isinstance(value, Sequence):
            self.violations.append(
                ParamValueError(
                    f"expected a sequence, got {type(value).__name__} ({rule})",
                    key_path=f"{self.name}.{key}",
                )
            )
            return None
        return list(value)

    def present(self, key: str) -> bool:
        value = self.raw(key)
        return value is not _MISSING and value is not None

    @property
    def mapping(self) -> Mapping[str, Any] | None:
        """The group content when it is a mapping, otherwise ``None``.

        Public so a reader helper can tell "absent / not a mapping" (an error already
        recorded by ``__init__``) from "present and empty" without touching privates.
        """
        return self._data

    # -- rule helpers -------------------------------------------------------
    def positive(self, key: str, *, rule: str, optional: bool = False) -> float | None:
        number = self.num(key, optional=optional, rule=rule)
        if number is not None and number <= 0.0:
            self.violations.append(
                ParamRangeError(
                    f"must be > 0, got {number!r} ({rule})", key_path=f"{self.name}.{key}"
                )
            )
        return number

    def non_negative(self, key: str, *, rule: str) -> float | None:
        number = self.num(key, rule=rule)
        if number is not None and number < 0.0:
            self.violations.append(
                ParamRangeError(
                    f"must be >= 0, got {number!r} ({rule})", key_path=f"{self.name}.{key}"
                )
            )
        return number

    def fixed_text(self, key: str, expected: str, *, rule: str) -> str | None:
        value = self.text(key, rule=rule)
        if value is not None and value != expected:
            self.violations.append(
                ParamConsistencyError(
                    f"frozen value is {expected!r}, got {value!r} ({rule})",
                    key_path=f"{self.name}.{key}",
                )
            )
        return value


class ParamLoader:
    """Sanctioned implementation of the frozen parameter contract (C1-C10).

    Stateless: no module-level mutable cache (C3), so concurrent loads cannot
    interfere and a test can inject its own mapping freely. Every returned object
    is a frozen dataclass (C2) and carries provenance (C6).
    """

    # ------------------------------------------------------------------ API
    def load(self, path: str | Path) -> QuadParams:
        """Read, validate and freeze a physical parameter file (C1)."""
        resolved = Path(path)
        raw = resolved.read_bytes()
        document = self._parse_yaml(raw, resolved)
        params = self._build_quad_params(document)
        return self._with_file_provenance(params, resolved, raw)

    def load_simulation_params(self, path: str | Path) -> SimulationParams:
        """Read, validate and freeze the numerical-method configuration."""
        resolved = Path(path)
        raw = resolved.read_bytes()
        document = self._parse_yaml(raw, resolved)
        return self._build_simulation_params(document)

    def from_mapping(self, mapping: Mapping[str, Any]) -> QuadParams:
        """Build a parameter set from an in-memory mapping (C8 test injection).

        Runs exactly the same validation as :meth:`load`; only the provenance
        source differs, and it is labelled ``<in-memory>`` so an experiment can
        never mistake an injected set for a file-backed one.
        """
        if not isinstance(mapping, Mapping):
            raise ParamValidationError(
                [ParamValueError(f"expected a mapping, got {type(mapping).__name__}")]
            )
        params = self._build_quad_params(mapping)
        canonical = json.dumps(mapping, sort_keys=True, default=str).encode("utf-8")
        return self._with_provenance(
            params,
            ParamProvenance(
                source_path=Path("<in-memory>"),
                source_sha256=hashlib.sha256(canonical).hexdigest(),
                schema_version=params.meta.schema_version,
            ),
        )

    # -------------------------------------------------------------- internals
    @staticmethod
    def _parse_yaml(raw: bytes, path: Path) -> Mapping[str, Any]:
        try:
            document = yaml.safe_load(raw.decode("utf-8"))
        except yaml.YAMLError as error:  # pragma: no cover - defensive
            raise ParamValidationError(
                [ParamValueError(f"YAML could not be parsed: {error}", key_path=str(path))]
            ) from error
        if not isinstance(document, Mapping):
            raise ParamValidationError(
                [
                    ParamValueError(
                        f"top level must be a mapping, got {type(document).__name__}",
                        key_path=str(path),
                    )
                ]
            )
        return document

    @staticmethod
    def _with_provenance(params: QuadParams, provenance: ParamProvenance) -> QuadParams:
        return QuadParams(
            meta=params.meta,
            body=params.body,
            frame=params.frame,
            motor=params.motor,
            mixer=params.mixer,
            environment=params.environment,
            estimation=params.estimation,
            control=params.control,
            provenance=provenance,
        )

    def _with_file_provenance(self, params: QuadParams, path: Path, raw: bytes) -> QuadParams:
        return self._with_provenance(
            params,
            ParamProvenance(
                source_path=path,
                source_sha256=hashlib.sha256(raw).hexdigest(),
                schema_version=params.meta.schema_version,
            ),
        )

    def _reject(
        self, violations: list[ParamError], mapping: Mapping[str, Any], *, physical_file: bool
    ) -> None:
        """V14 / SEP-1: refuse a file that carries the other kind of parameter."""
        if physical_file:
            stray = sorted(set(mapping) & _NUMERICAL_METHOD_KEYS)
            for key in stray:
                violations.append(
                    ParamConsistencyError(
                        "numerical-method key must live in configs/simulation_params.yaml, "
                        "not in the physical parameter file (V14 / SEP-1)",
                        key_path=key,
                    )
                )
        else:
            stray = sorted(set(mapping) & _PHYSICAL_GROUPS)
            for key in stray:
                violations.append(
                    ParamConsistencyError(
                        "physical parameter group must live in configs/quad_params.yaml, "
                        "not in the simulation parameter file (V14 / SEP-1)",
                        key_path=key,
                    )
                )

    # ------------------------------------------------------------ quad params
    def _build_quad_params(self, mapping: Mapping[str, Any]) -> QuadParams:
        violations: list[ParamError] = []
        # Read the numeric policy on float_dtype-independent settings first.
        self._reject(violations, mapping, physical_file=True)

        meta = self._read_meta(_GroupReader("meta", mapping.get("meta", _MISSING), violations))
        body = self._read_body(_GroupReader("body", mapping.get("body", _MISSING), violations))
        frame = self._read_frame(_GroupReader("frame", mapping.get("frame", _MISSING), violations))
        motor = self._read_motor(_GroupReader("motor", mapping.get("motor", _MISSING), violations))
        mixer = self._read_mixer(_GroupReader("mixer", mapping.get("mixer", _MISSING), violations))
        environment = self._read_environment(
            _GroupReader("environment", mapping.get("environment", _MISSING), violations)
        )
        estimation = self._read_estimation(
            _GroupReader("estimation", mapping.get("estimation", _MISSING), violations)
        )
        control = self._read_control(
            _GroupReader("control", mapping.get("control", _MISSING), violations)
        )

        self._cross_checks(
            violations,
            body=body,
            frame=frame,
            motor=motor,
            environment=environment,
            control=control,
        )

        if violations:
            raise ParamValidationError(violations)

        assert meta is not None and body is not None and frame is not None
        assert motor is not None and mixer is not None and environment is not None
        return QuadParams(
            meta=meta,
            body=body,
            frame=frame,
            motor=motor,
            mixer=mixer,
            environment=environment,
            estimation=estimation,
            control=control,
            provenance=ParamProvenance(
                source_path=Path("<unset>"), source_sha256="", schema_version=meta.schema_version
            ),
        )

    def _read_meta(self, group: _GroupReader) -> Meta | None:
        schema_version = group.text("schema_version", rule="V1")
        raw_status = group.text("status", rule="V2")
        status: ParamStatus | None = None
        if raw_status is not None:
            try:
                status = ParamStatus(raw_status)
            except ValueError:
                group.violations.append(
                    ParamValueError(
                        f"unknown status {raw_status!r}; expected one of "
                        f"{[member.value for member in ParamStatus]} (V2)",
                        key_path="meta.status",
                    )
                )
        if status is ParamStatus.UNCONFIRMED:
            group.violations.append(
                ParamUnconfirmedError(
                    "meta.status is 'unconfirmed': simulation must not run (V2 / D-005)",
                    key_path="meta.status",
                )
            )
        confirmed_by = group.text("confirmed_by", optional=True)
        confirmed_at = group.text("confirmed_at", optional=True)
        units_policy = group.text("units_policy", optional=True)
        frames_ref = group.text("frames_ref", optional=True)
        policy_ref = group.text("policy_ref", optional=True)
        note = group.text("note", optional=True)
        if None in (schema_version, status):
            return None
        return Meta(
            schema_version=schema_version,  # type: ignore[arg-type]
            status=status,  # type: ignore[arg-type]
            confirmed_by=confirmed_by,
            confirmed_at=confirmed_at,
            units_policy=units_policy or "",
            frames_ref=frames_ref or "",
            policy_ref=policy_ref or "",
            note=note or "",
        )

    def _read_body(self, group: _GroupReader) -> BodyParams | None:
        mass_kg = group.positive("mass_kg", rule="V4")
        inertia = self._read_vec3_named(group, "inertia_kgm2", ("Ixx", "Iyy", "Izz"), rule="V1")
        products = self._read_vec3_named(
            group, "inertia_products_kgm2", ("Ixy", "Ixz", "Iyz"), rule="V1"
        )
        com_offset = group.vec3("com_offset_body_m", rule="V1")
        drag_linear = group.vec3("drag_coefficient_linear_body", rule="V1")
        drag_angular = group.vec3("drag_coefficient_angular_body", rule="V1")
        if None in (mass_kg, inertia, products, com_offset, drag_linear, drag_angular):
            # Still report every independent problem that could be evaluated: a
            # missing mass must not hide an impossible inertia tensor (C5).
            self._check_inertia(group, inertia)
            self._check_centre_of_mass(group, com_offset)
            return None
        assert mass_kg is not None and inertia is not None and products is not None
        assert com_offset is not None and drag_linear is not None and drag_angular is not None
        inertia_obj = Inertia(Ixx=inertia[0], Iyy=inertia[1], Izz=inertia[2])
        products_obj = InertiaProducts(Ixy=products[0], Ixz=products[1], Iyz=products[2])
        self._check_inertia(group, inertia)
        self._check_centre_of_mass(group, com_offset)

        return BodyParams(
            mass_kg=mass_kg,
            inertia_kgm2=inertia_obj,
            inertia_products_kgm2=products_obj,
            com_offset_body_m=com_offset,
            drag_coefficient_linear_body=drag_linear,
            drag_coefficient_angular_body=drag_angular,
        )

    @staticmethod
    def _check_inertia(group: _GroupReader, inertia: tuple[float, float, float] | None) -> None:
        """V5 - an inertia tensor must be positive definite and realisable."""
        if inertia is None:
            return
        ixx, iyy, izz = inertia
        for name, value in (("Ixx", ixx), ("Iyy", iyy), ("Izz", izz)):
            if value <= 0.0:
                group.violations.append(
                    ParamConsistencyError(
                        f"{name} must be > 0 for a positive-definite inertia tensor (V5)",
                        key_path=f"body.inertia_kgm2.{name}",
                    )
                )
        for name, lhs, rhs in (
            ("Ixx", iyy + izz, ixx),
            ("Iyy", ixx + izz, iyy),
            ("Izz", ixx + iyy, izz),
        ):
            if lhs < rhs:
                group.violations.append(
                    ParamConsistencyError(
                        f"triangle inequality violated: {name} > sum of the other two is not "
                        f"realisable by any mass distribution (V5)",
                        key_path=f"body.inertia_kgm2.{name}",
                    )
                )

    @staticmethod
    def _check_centre_of_mass(group: _GroupReader, com_offset: Vector3 | None) -> None:
        """V12 / AS-2 / D-019 - the CoM-form Euler equation requires a zero offset."""
        if com_offset is None:
            return
        if any((com_offset.x, com_offset.y, com_offset.z)):
            group.violations.append(
                ParamConsistencyError(
                    "com_offset_body_m must be [0,0,0]: a non-zero offset invalidates the "
                    "CoM-form Euler equation (V12 / AS-2 / D-019)",
                    key_path="body.com_offset_body_m",
                )
            )

    @staticmethod
    def _read_vec3_named(
        group: _GroupReader, key: str, names: tuple[str, str, str], *, rule: str
    ) -> tuple[float, float, float] | None:
        values: list[float] = []
        for name in names:
            value = group.num(f"{key}.{name}", rule=rule)
            if value is None:
                return None
            values.append(value)
        return (values[0], values[1], values[2])

    def _read_frame(self, group: _GroupReader) -> FrameParams | None:
        raw_layout = group.text("layout", rule="V1")
        layout: FrameLayout | None = None
        if raw_layout is not None:
            try:
                layout = FrameLayout(raw_layout)
            except ValueError:
                group.violations.append(
                    ParamValueError(
                        f"unknown layout {raw_layout!r}; only "
                        f"{[m.value for m in FrameLayout]} is frozen (D-013)",
                        key_path="frame.layout",
                    )
                )
        rotor_count = group.integer("rotor_count", rule="V6")
        arm_length_m = group.positive("arm_length_m", rule="V6")
        plane_offset = group.num("rotor_plane_offset_body_m", rule="V1")
        raw_rotors = group.items("rotors", rule="V6")

        rotors: list[RotorSpec] = []
        if raw_rotors is not None:
            for index, entry in enumerate(raw_rotors):
                path = f"frame.rotors[{index}]"
                if not isinstance(entry, Mapping):
                    group.violations.append(
                        ParamValueError("rotor entry must be a mapping", key_path=path)
                    )
                    continue
                rotor_id = entry.get("id", _MISSING)
                spin = entry.get("spin", _MISSING)
                if rotor_id is _MISSING or spin is _MISSING:
                    group.violations.append(
                        ParamMissingError("rotor needs both 'id' and 'spin' (V1)", key_path=path)
                    )
                    continue
                if not _is_number(rotor_id) or not float(rotor_id).is_integer():
                    group.violations.append(
                        ParamValueError("rotor id must be an integer", key_path=f"{path}.id")
                    )
                    continue
                if spin not in (-1, 1):
                    group.violations.append(
                        ParamConsistencyError(
                            f"spin must be +1 (CCW about +z_b) or -1 (CW), got {spin!r} (V7)",
                            key_path=f"{path}.spin",
                        )
                    )
                    continue
                rotors.append(RotorSpec(id=int(rotor_id), spin=SpinDirection(int(spin))))

        if rotor_count is not None and raw_rotors is not None and rotor_count != len(raw_rotors):
            group.violations.append(
                ParamConsistencyError(
                    f"rotor_count is {rotor_count} but {len(raw_rotors)} rotor records were "
                    f"given (V6)",
                    key_path="frame.rotor_count",
                )
            )
        if rotor_count is not None and rotor_count != 4:
            group.violations.append(
                ParamConsistencyError(
                    f"only the 4-rotor X configuration is frozen, got rotor_count={rotor_count} "
                    f"(V6 / D-013)",
                    key_path="frame.rotor_count",
                )
            )
        if len(rotors) == 4:
            ids = [rotor.id for rotor in rotors]
            if sorted(ids) != [0, 1, 2, 3]:
                group.violations.append(
                    ParamConsistencyError(
                        f"rotor ids must be exactly 0,1,2,3, got {sorted(ids)} (V6)",
                        key_path="frame.rotors",
                    )
                )
            # V7 / mixer_model.md §2.2 - adjacent opposite, diagonal equal.
            for index in range(4):
                current = rotors[index].spin
                adjacent = rotors[(index + 1) % 4].spin
                if int(current) * int(adjacent) != -1:
                    group.violations.append(
                        ParamConsistencyError(
                            f"adjacent rotors {index} and {(index + 1) % 4} must spin in "
                            f"opposite directions (V7 / rule R-1)",
                            key_path=f"frame.rotors[{index}].spin",
                        )
                    )
            if rotors[0].spin is not rotors[2].spin or rotors[1].spin is not rotors[3].spin:
                group.violations.append(
                    ParamConsistencyError(
                        "diagonal rotors (0,2) and (1,3) must spin the same way (V7 / rule R-2)",
                        key_path="frame.rotors",
                    )
                )

        if None in (layout, rotor_count, arm_length_m, plane_offset):
            return None
        return FrameParams(
            layout=layout,  # type: ignore[arg-type]
            arm_length_m=arm_length_m,  # type: ignore[arg-type]
            rotor_count=rotor_count,  # type: ignore[arg-type]
            rotor_plane_offset_body_m=plane_offset,  # type: ignore[arg-type]
            rotors=tuple(rotors),
        )

    def _read_motor(self, group: _GroupReader) -> MotorParams | None:
        kt = group.positive("thrust_coefficient_kT_N_per_radps2", rule="V8")
        kq = group.positive("torque_coefficient_kQ_Nm_per_radps2", rule="V8")
        curve_order = group.integer("thrust_curve_order", rule="V8")
        coefficients = group.raw("thrust_curve_coefficients")
        time_constant = group.num("first_order_time_constant_s", rule="V13")
        omega_min = group.non_negative("omega_min_radps", rule="V8")
        omega_max = group.positive("omega_max_radps", rule="V8")
        command_lower = group.num("command_lower_bound", rule="V10")
        command_upper = group.num("command_upper_bound", rule="V10")
        unbalance = group.num("rotor_direction_unbalance", optional=True)

        if omega_min is not None and omega_max is not None and omega_max <= omega_min:
            group.violations.append(
                ParamRangeError(
                    f"omega_max ({omega_max}) must exceed omega_min ({omega_min}) (V8)",
                    key_path="motor.omega_max_radps",
                )
            )
        both_bounds = command_lower is not None and command_upper is not None
        if both_bounds and command_lower >= command_upper:  # type: ignore[operator]
            group.violations.append(
                ParamRangeError(
                    f"command_lower_bound ({command_lower}) must be below command_upper_bound "
                    f"({command_upper}) (V10)",
                    key_path="motor.command_lower_bound",
                )
            )
        # A-07: v1 implements the quadratic baseline only. Any other order would
        # silently disagree with the motor model, so it is rejected.
        if curve_order is not None and curve_order != 2:
            group.violations.append(
                ParamConsistencyError(
                    f"v1 implements only the quadratic thrust curve (order 2), got order "
                    f"{curve_order}; a higher-order model must be added to core/motor first "
                    f"(V8 / A-07)",
                    key_path="motor.thrust_curve_order",
                )
            )
        if curve_order == 2 and coefficients is not None:
            group.violations.append(
                ParamConsistencyError(
                    "thrust_curve_coefficients must be null for the quadratic baseline; "
                    "kT already carries the coefficient (V8)",
                    key_path="motor.thrust_curve_coefficients",
                )
            )
        # V13 / AS-1 / D-018 - any motor lag would require state augmentation.
        if time_constant is not None and time_constant != 0.0:
            group.violations.append(
                ParamConsistencyError(
                    f"first_order_time_constant_s must be 0.0: the frozen 13-dimensional state "
                    f"has no rotor-speed entries, so motor dynamics would require augmenting it "
                    f"to 13+N (V13 / AS-1 / D-018), got {time_constant!r}",
                    key_path="motor.first_order_time_constant_s",
                )
            )
        required = (kt, kq, curve_order, time_constant, omega_min, omega_max)
        if None in required or None in (command_lower, command_upper):
            return None
        return MotorParams(
            thrust_coefficient_kT_N_per_radps2=kt,  # type: ignore[arg-type]
            torque_coefficient_kQ_Nm_per_radps2=kq,  # type: ignore[arg-type]
            thrust_curve_order=curve_order,  # type: ignore[arg-type]
            thrust_curve_coefficients=None,
            first_order_time_constant_s=time_constant,  # type: ignore[arg-type]
            omega_min_radps=omega_min,  # type: ignore[arg-type]
            omega_max_radps=omega_max,  # type: ignore[arg-type]
            command_lower_bound=command_lower,  # type: ignore[arg-type]
            command_upper_bound=command_upper,  # type: ignore[arg-type]
            rotor_direction_unbalance=unbalance,
        )

    def _read_mixer(self, group: _GroupReader) -> MixerParams | None:
        # parameter_management.md §6 - the matrix is derived; the key exists only
        # to state that rule, so a non-null value is a violation.
        if group.present("mixing_matrix"):
            group.violations.append(
                ParamConsistencyError(
                    "mixing_matrix must be null: it is derived from geometry and motor "
                    "coefficients (formula X-7), never authored by hand",
                    key_path="mixer.mixing_matrix",
                )
            )
        allocation_method = group.fixed_text(
            "allocation_method", _FROZEN_ALLOCATION_METHOD, rule="V1"
        )
        saturation = group.fixed_text("saturation_strategy", _FROZEN_SATURATION_STRATEGY, rule="V1")
        output = group.fixed_text("allocator_output", _FROZEN_ALLOCATOR_OUTPUT, rule="V1")
        reference = group.text("torque_sign_convention_ref", rule="V1")
        if None in (allocation_method, saturation, output, reference):
            return None
        return MixerParams(
            mixing_matrix=None,
            allocation_method=allocation_method,
            saturation_strategy=saturation,
            allocator_output=output,
            torque_sign_convention_ref=reference,  # type: ignore[arg-type]
        )

    def _read_environment(self, group: _GroupReader) -> EnvironmentParams | None:
        gravity = group.positive("gravity_mps2", rule="V9")
        air_density = group.num("air_density_kgpm3", optional=True)
        if air_density is not None and air_density < 0.0:
            group.violations.append(
                ParamRangeError("must be >= 0", key_path="environment.air_density_kgpm3")
            )
        wind = group.vec3("wind_velocity_world_mps", rule="V1")
        ground_effect = group.flag("ground_effect_enabled", optional=True)
        if gravity is None or wind is None:
            return None
        return EnvironmentParams(
            gravity_mps2=gravity,
            air_density_kgpm3=air_density,
            wind_velocity_world_mps=wind,
            ground_effect_enabled=ground_effect,
        )

    def _read_estimation(self, group: _GroupReader) -> EstimationParams:
        """Estimation fields are optional (A-12): absent means ideal state feedback."""
        return EstimationParams(
            imu_accel_noise_std_mps2=group.num("imu_accel_noise_std_mps2", optional=True),
            imu_gyro_noise_std_radps=group.num("imu_gyro_noise_std_radps", optional=True),
            imu_bias_random_walk=group.num("imu_bias_random_walk", optional=True),
            estimator=group.text("estimator", optional=True),
        )

    def _read_control(self, group: _GroupReader) -> ControlParams:
        """Read the control-design groups (schema 2.3.0; rulings D-037/D-039/D-040/D-043).

        This replaced the Phase 2 behaviour, where every control group was an opaque
        ``Mapping[str, float] | None``. The typed groups exist for two reasons:

        1. **booleans.** ``enable_rate_ff`` / ``enable_gyro_ff`` (D-039) cannot be
           represented in a ``float`` mapping without coercing them to ``0.0``/``1.0``,
           which would make "feedforward switched off" indistinguishable from "gain is
           zero". They are read with :meth:`_GroupReader.flag`, so a YAML ``0``/``1``
           is **rejected** rather than silently accepted.
        2. **A frozen key set.** Each group now has a fixed, documented key list, so a
           typo such as the pre-D-040 ``kp_rate`` no longer loads as an unread extra
           entry: it is reported as an unknown key. This is what makes the "old
           configuration cannot load" guarantee in ``docs/control/phase3b3a_decisions.md``
           verifiable rather than aspirational.

        Rate and attitude groups are **required** (V1): the Phase 3B designs are frozen,
        so a ``null`` group is a hard error. Altitude/position and ``limits.max_thrust_N``
        remain optional until Phase 4 designs them (CL-1).
        """
        rate = self._read_rate_control(group)
        attitude = self._read_attitude_control(group)
        altitude = self._read_altitude_control(group)
        position = self._read_position_control(group)

        raw_limits = group.raw("limits")
        limits_reader = _GroupReader("control.limits", raw_limits, group.violations)
        max_thrust = limits_reader.num("max_thrust_N", optional=True)
        if max_thrust is not None and max_thrust <= 0.0:
            group.violations.append(
                ParamRangeError(
                    f"must be > 0, got {max_thrust!r} (V10)",
                    key_path="control.limits.max_thrust_N",
                )
            )
        # D-043: max_tilt_rad moved to control.attitude. A copy left behind here would
        # be a second source of truth for one physical limit (parameter_management.md
        # §6), so it is rejected with a pointer to the migration instead of being
        # silently ignored.
        if limits_reader.present("max_tilt_rad"):
            group.violations.append(
                ParamConsistencyError(
                    "control.limits.max_tilt_rad was MOVED to control.attitude.max_tilt_rad "
                    "in schema 2.3.0: it is an attitude-loop command limit, and keeping a "
                    "copy here would create a second source of truth (D-043)",
                    key_path="control.limits.max_tilt_rad",
                )
            )
        self._reject_unknown_keys(limits_reader, ("max_thrust_N", "max_tilt_rad"), rule="D-043")
        return ControlParams(
            rate=rate,
            attitude=attitude,
            altitude=altitude,
            position=position,
            limits=ControlLimits(max_thrust_N=max_thrust),
        )

    def _read_rate_control(self, group: _GroupReader) -> RateControlParams | None:
        """Read ``control.rate`` (14 frozen keys, D-039/D-040)."""
        reader = _GroupReader("control.rate", group.raw("rate"), group.violations)
        if reader.mapping is None:
            reader.violations.append(
                ParamMissingError(
                    "the rate-control group is required since schema 2.3.0: the Phase 3B-1 "
                    "design is frozen, so 'no rate controller configured' is no longer a "
                    "valid state (V1 / D-040)",
                    key_path="control.rate",
                )
            )
            return None

        numeric_keys = (
            "kp_rate_roll",
            "kp_rate_pitch",
            "kp_rate_yaw",
            "ki_rate_roll",
            "ki_rate_pitch",
            "ki_rate_yaw",
            "kd_rate_roll",
            "kd_rate_pitch",
            "kd_rate_yaw",
            "integral_limit_body_rad",
            "u_max_body_radps2",
            "torque_limit_body_Nm",
        )
        switch_keys = ("enable_rate_ff", "enable_gyro_ff")
        gains: dict[str, float] = {}
        for key in numeric_keys:
            value = reader.num(key, rule="V1")
            if value is not None:
                gains[key] = value
        enable_rate_ff = reader.flag("enable_rate_ff", rule="V1")
        enable_gyro_ff = reader.flag("enable_gyro_ff", rule="V1")

        self._reject_unknown_keys(reader, (*numeric_keys, *switch_keys), rule="D-039/D-040")
        self._check_rate_gain_values(reader, gains)

        if len(gains) != len(numeric_keys) or enable_rate_ff is None or enable_gyro_ff is None:
            return None
        return RateControlParams(
            kp_rate_roll=gains["kp_rate_roll"],
            kp_rate_pitch=gains["kp_rate_pitch"],
            kp_rate_yaw=gains["kp_rate_yaw"],
            ki_rate_roll=gains["ki_rate_roll"],
            ki_rate_pitch=gains["ki_rate_pitch"],
            ki_rate_yaw=gains["ki_rate_yaw"],
            kd_rate_roll=gains["kd_rate_roll"],
            kd_rate_pitch=gains["kd_rate_pitch"],
            kd_rate_yaw=gains["kd_rate_yaw"],
            integral_limit_body_rad=gains["integral_limit_body_rad"],
            u_max_body_radps2=gains["u_max_body_radps2"],
            torque_limit_body_Nm=gains["torque_limit_body_Nm"],
            enable_rate_ff=enable_rate_ff,
            enable_gyro_ff=enable_gyro_ff,
        )

    @staticmethod
    def _check_rate_gain_values(reader: _GroupReader, gains: Mapping[str, float]) -> None:
        """Bounds for the rate gains (implementation clarity items CL-4/CL-5).

        ``kp``/``ki`` are frequencies (1/s, 1/s^2) and must be **strictly** positive: a
        zero gain silently disables a loop, which must be an explicit configuration
        decision rather than a value that happens to read as "configured". ``kd`` is a
        dimensionless damping ratio and only has to be non-negative; the integral bound
        is a magnitude and only has to be non-negative.
        """
        for name, value in gains.items():
            path = f"control.rate.{name}"
            if name.startswith("integral_limit"):
                if value < 0.0:
                    reader.violations.append(
                        ParamRangeError(
                            f"must be >= 0, got {value!r} (integral bound, CL-5)", key_path=path
                        )
                    )
                continue
            if name.startswith("kd_rate"):
                if value < 0.0:
                    reader.violations.append(
                        ParamRangeError(
                            f"a derivative gain must be >= 0, got {value!r}; a negative value "
                            f"would mean negative damping (CL-4)",
                            key_path=path,
                        )
                    )
                continue
            if value <= 0.0:
                reader.violations.append(
                    ParamValueError(
                        f"a proportional/integral gain is a frequency and must be > 0, got "
                        f"{value!r}; a zero gain would switch the loop off silently instead "
                        f"of by an explicit decision (CL-4)",
                        key_path=path,
                    )
                )

    def _read_attitude_control(self, group: _GroupReader) -> AttitudeControlParams | None:
        """Read ``control.attitude`` (5 frozen keys, D-040/D-043).

        There is deliberately no ``ki_att_*`` key: the attitude loop carries no integral
        term (ruling D-036 / AT-21), and an unknown key is rejected by
        :meth:`_reject_unknown_keys`, so a legacy or speculative integral gain cannot
        slip in unread.
        """
        reader = _GroupReader("control.attitude", group.raw("attitude"), group.violations)
        if reader.mapping is None:
            reader.violations.append(
                ParamMissingError(
                    "the attitude-control group is required since schema 2.3.0: the Phase 3B-2 "
                    "design is frozen, so 'no attitude controller configured' is no longer a "
                    "valid state (V1 / D-040)",
                    key_path="control.attitude",
                )
            )
            return None

        keys = ("kp_att_roll", "kp_att_pitch", "kp_att_yaw", "max_tilt_rad", "max_yaw_rate_radps")
        values: dict[str, float] = {}
        for key in keys:
            value = reader.num(key, rule="V1")
            if value is not None:
                values[key] = value
        self._reject_unknown_keys(reader, keys, rule="D-043")

        for key in ("kp_att_roll", "kp_att_pitch", "kp_att_yaw"):
            value = values.get(key)
            if value is not None and value <= 0.0:
                reader.violations.append(
                    ParamValueError(
                        f"an attitude gain is a frequency and must be > 0, got {value!r} (CL-4)",
                        key_path=f"control.attitude.{key}",
                    )
                )
        max_tilt = values.get("max_tilt_rad")
        if max_tilt is not None and not 0.0 < max_tilt <= math.pi / 2.0:
            reader.violations.append(
                ParamRangeError(
                    f"max_tilt_rad must lie in (0, pi/2]; a tilt bound beyond 90 deg is not a "
                    f"meaningful attitude-error limit, got {max_tilt!r} (CL-5)",
                    key_path="control.attitude.max_tilt_rad",
                )
            )
        max_yaw = values.get("max_yaw_rate_radps")
        if max_yaw is not None and max_yaw <= 0.0:
            reader.violations.append(
                ParamRangeError(
                    f"max_yaw_rate_radps must be > 0, got {max_yaw!r} (CL-5)",
                    key_path="control.attitude.max_yaw_rate_radps",
                )
            )
        if len(values) != len(keys):
            return None
        return AttitudeControlParams(
            kp_att_roll=values["kp_att_roll"],
            kp_att_pitch=values["kp_att_pitch"],
            kp_att_yaw=values["kp_att_yaw"],
            max_tilt_rad=values["max_tilt_rad"],
            max_yaw_rate_radps=values["max_yaw_rate_radps"],
        )

    def _read_altitude_control(self, group: _GroupReader) -> AltitudeControlParams | None:
        """Read ``control.altitude`` (6 frozen keys; Phase 4-4 / D-059 / D-060).

        Optional, following CL-1: the Phase 4 *designs* are frozen but the outer loop is
        not implemented, so "no outer loop configured" is still a legitimate state and a
        ``null`` group stays legal. This is the same reasoning that kept
        ``limits.max_thrust_N`` optional, and it is deliberately **not** generalised to
        the rate/attitude groups, whose designs made ``null`` a hard error in 2.3.0:
        those loops exist, these do not yet.

        Note the absence of a ``ki_altitude`` key. That is intentional, not an
        oversight: CL-4 requires every ``ki_*`` to be strictly positive, so an explicit
        integral gain could not express a pure-PD outer loop. The dimensionless
        ``ratio_ki_altitude`` keeps ``ki`` derived and is legitimately allowed to be 0.
        """
        keys = (
            "kp_altitude",
            "kd_altitude",
            "ratio_ki_altitude",
            "a_max_up_mps2",
            "ratio_max_down_altitude",
            "integral_limit_altitude_m",
        )
        read = self._read_outer_loop_numbers(
            group, group_name="altitude", keys=keys, display="AltitudeControlParams"
        )
        if read is None:
            return None
        reader, values = read

        kp = values["kp_altitude"]
        if kp <= 0.0:
            reader.violations.append(
                ParamValueError(
                    f"the altitude proportional gain maps a position error to an "
                    f"acceleration and must be > 0 (it is 1/s^2), got {kp!r} (CL-4)",
                    key_path="control.altitude.kp_altitude",
                )
            )
        kd = values["kd_altitude"]
        if kd < 0.0:
            reader.violations.append(
                ParamValueError(
                    f"a negative derivative gain is negative damping, got {kd!r} (CL-4)",
                    key_path="control.altitude.kd_altitude",
                )
            )
        ratio_ki = values["ratio_ki_altitude"]
        if ratio_ki < 0.0:
            reader.violations.append(
                ParamValueError(
                    f"ratio_ki_altitude is dimensionless and must be >= 0; 0 selects a "
                    f"pure-PD altitude loop, got {ratio_ki!r} (CL-5)",
                    key_path="control.altitude.ratio_ki_altitude",
                )
            )
        a_max_up = values["a_max_up_mps2"]
        if a_max_up <= 0.0:
            reader.violations.append(
                ParamRangeError(
                    f"a_max_up_mps2 must be > 0, got {a_max_up!r} (CL-5)",
                    key_path="control.altitude.a_max_up_mps2",
                )
            )
        # The ratio form makes a_max_down <= g structural, so this only has to catch a
        # value that is not a fraction at all (0 would disable the descent bound, and it
        # is expressed as a ratio precisely so that "no downward acceleration allowed"
        # cannot masquerade as a limit).
        ratio_down = values["ratio_max_down_altitude"]
        if not 0.0 < ratio_down <= 1.0:
            reader.violations.append(
                ParamRangeError(
                    f"ratio_max_down_altitude must lie in (0, 1]: the descent-side "
                    f"acceleration is ratio * g, and free fall is the physical floor "
                    f"because thrust cannot be negative (P4-FV9), got {ratio_down!r} (CL-5)",
                    key_path="control.altitude.ratio_max_down_altitude",
                )
            )
        integral_limit = values["integral_limit_altitude_m"]
        if integral_limit <= 0.0:
            reader.violations.append(
                ParamRangeError(
                    f"integral_limit_altitude_m must be > 0: a zero bound would disable "
                    f"the integral without reporting it, got {integral_limit!r} (CL-5)",
                    key_path="control.altitude.integral_limit_altitude_m",
                )
            )
        return AltitudeControlParams(
            kp_altitude=kp,
            kd_altitude=kd,
            ratio_ki_altitude=ratio_ki,
            a_max_up_mps2=a_max_up,
            ratio_max_down_altitude=ratio_down,
            integral_limit_altitude_m=integral_limit,
        )

    def _read_position_control(self, group: _GroupReader) -> PositionControlParams | None:
        """Read ``control.position`` (4 frozen keys; Phase 4-4 / D-059 / D-060).

        Holds the two **horizontal** channels only. The vertical channel lives in
        ``control.altitude``, so a ``_z`` key here is rejected as unknown rather than
        accepted: two keys steering one channel is the duplicate-source failure mode
        ``parameter_management.md`` §6 forbids.

        There is likewise no ``a_max_horizontal_mps2``: the horizontal bound is derived
        per step from the tilt bound and the current vertical force, so no stored value
        can disagree with the attitude loop's own limit.
        """
        keys = (
            "kp_position",
            "kd_position",
            "ratio_ki_position",
            "integral_limit_position_m",
        )
        read = self._read_outer_loop_numbers(
            group, group_name="position", keys=keys, display="PositionControlParams"
        )
        if read is None:
            return None
        reader, values = read

        kp = values["kp_position"]
        if kp <= 0.0:
            reader.violations.append(
                ParamValueError(
                    f"the position proportional gain maps a position error to an "
                    f"acceleration and must be > 0 (it is 1/s^2), got {kp!r} (CL-4)",
                    key_path="control.position.kp_position",
                )
            )
        kd = values["kd_position"]
        if kd < 0.0:
            reader.violations.append(
                ParamValueError(
                    f"a negative derivative gain is negative damping, got {kd!r} (CL-4)",
                    key_path="control.position.kd_position",
                )
            )
        ratio_ki = values["ratio_ki_position"]
        if ratio_ki < 0.0:
            reader.violations.append(
                ParamValueError(
                    f"ratio_ki_position is dimensionless and must be >= 0; 0 selects a "
                    f"pure-PD position loop, got {ratio_ki!r} (CL-5)",
                    key_path="control.position.ratio_ki_position",
                )
            )
        integral_limit = values["integral_limit_position_m"]
        if integral_limit <= 0.0:
            reader.violations.append(
                ParamRangeError(
                    f"integral_limit_position_m must be > 0: a zero bound would disable "
                    f"the integral without reporting it, got {integral_limit!r} (CL-5)",
                    key_path="control.position.integral_limit_position_m",
                )
            )
        return PositionControlParams(
            kp_position=kp,
            kd_position=kd,
            ratio_ki_position=ratio_ki,
            integral_limit_position_m=integral_limit,
        )

    def _read_outer_loop_numbers(
        self, group: _GroupReader, *, group_name: str, keys: tuple[str, ...], display: str
    ) -> tuple[_GroupReader, dict[str, float]] | None:
        """Read the numeric keys of an outer-loop group, or ``None`` when it is absent.

        Returns the reader alongside the values so the caller can attach its own
        range violations to the same group without constructing a second reader (which
        would re-report an absent group as a violation).

        Shared by ``altitude`` and ``position`` so that the two groups cannot drift in
        how they are read: both are optional (CL-1), both have a frozen key set, and both
        reject unknown keys rather than masking a typo.

        ``null`` (or an absent key) means **not configured** and is legal - the outer loop
        is designed but not implemented, so "no outer loop" is still an honest state, the
        same reasoning that keeps ``limits.max_thrust_N`` optional. An **explicit object**
        must satisfy the full frozen key set, so ``{}`` is rejected: unlike the
        pre-2.4.0 placeholder it is no longer an "empty, undesigned loop" but a designed
        loop missing every gain.
        """
        value = group.raw(group_name)
        if value is _MISSING or value is None:
            return None
        if not isinstance(value, Mapping):
            group.violations.append(
                ParamValueError(
                    f"expected a mapping or null, got {type(value).__name__}",
                    key_path=f"control.{group_name}",
                )
            )
            return None

        reader = _GroupReader(f"control.{group_name}", value, group.violations)
        values: dict[str, float] = {}
        for key in keys:
            number = reader.num(key, rule="V1")
            if number is not None:
                values[key] = number
        self._reject_unknown_keys(reader, keys, rule=display)
        if len(values) != len(keys):
            return None
        return reader, values

    @staticmethod
    def _reject_unknown_keys(reader: _GroupReader, allowed: tuple[str, ...], *, rule: str) -> None:
        """Report any key that is not part of the frozen group (typo / legacy guard).

        A key the loader does not read is a silent no-op: the file would look
        configured while the value had no effect. Rejecting it is what turns
        "the old configuration cannot load" into a tested guarantee.
        """
        data = reader.mapping
        if data is None:
            return
        for key in sorted(set(data) - set(allowed)):
            reader.violations.append(
                ParamValueError(
                    f"unknown key {key!r}; the frozen key set is {sorted(allowed)} ({rule}). "
                    f"An unread key is a silent no-op, so it is rejected instead",
                    key_path=f"{reader.name}.{key}",
                )
            )

    # --------------------------------------------------------- cross-group V11
    def _cross_checks(
        self,
        violations: list[ParamError],
        *,
        body: BodyParams | None,
        frame: FrameParams | None,
        motor: MotorParams | None,
        environment: EnvironmentParams | None,
        control: ControlParams | None = None,
    ) -> None:
        # V15 runs before the early return below: it needs only mass, gravity, the thrust
        # bound and the altitude gains, so a broken kT/kQ or an incomplete frame must not
        # suppress it (and must not be reported as the reason it did not run).
        if body is not None and environment is not None:
            self._check_outer_loop_capability(
                violations, body=body, environment=environment, control=control
            )

        if body is None or frame is None or motor is None or environment is None:
            return
        kt = motor.thrust_coefficient_kT_N_per_radps2
        kq = motor.torque_coefficient_kQ_Nm_per_radps2

        # Only run the self-consistency checks when the inputs are individually
        # valid; otherwise the per-field range violations above already report the
        # problem and these checks would divide by zero or take sqrt of a negative.
        if kt <= 0.0 or kq <= 0.0 or body.mass_kg <= 0.0 or environment.gravity_mps2 <= 0.0:
            return
        if frame.rotor_count <= 0:
            return

        # V11(a) - kQ/kT is a length; outside this range a unit error is near certain.
        low, high = _TORQUE_TO_THRUST_RATIO_M_BOUNDS
        ratio = kq / kt
        if not low <= ratio <= high:
            violations.append(
                ParamConsistencyError(
                    f"kQ/kT = {ratio!r} m is outside the plausible range [{low}, {high}] m; "
                    f"check the units of kT and kQ (V11)",
                    key_path="motor.torque_coefficient_kQ_Nm_per_radps2",
                )
            )

        # V11(b) - the vehicle must be able to hover (M-15 with X-16).
        hover_n = body.mass_kg * environment.gravity_mps2 / (frame.rotor_count * kt)
        omega_hover = math.sqrt(hover_n)
        if not motor.omega_min_radps <= omega_hover <= motor.omega_max_radps:
            violations.append(
                ParamConsistencyError(
                    f"hover requires omega = {omega_hover:.6g} rad/s, outside "
                    f"[{motor.omega_min_radps}, {motor.omega_max_radps}]; this parameter set "
                    f"describes a vehicle that cannot hover (V11 / M-15)",
                    key_path="motor.thrust_coefficient_kT_N_per_radps2",
                )
            )
        span = motor.omega_max_radps - motor.omega_min_radps
        if span > 0.0:
            hover_command = (omega_hover - motor.omega_min_radps) / span
            if not motor.command_lower_bound <= hover_command <= motor.command_upper_bound:
                violations.append(
                    ParamConsistencyError(
                        f"hover command u = {hover_command:.6g} lies outside "
                        f"[{motor.command_lower_bound}, {motor.command_upper_bound}] "
                        f"(V11 / M-15)",
                        key_path="motor.command_upper_bound",
                    )
                )

    def _check_outer_loop_capability(
        self,
        violations: list[ParamError],
        *,
        body: BodyParams,
        environment: EnvironmentParams,
        control: ControlParams | None,
    ) -> None:
        """V15: ``a_max_up_mps2 <= max_thrust_N / m - g`` (Phase 4-4, D-059 §9.1).

        The vertical acceleration the outer loop may demand cannot exceed what the
        collective-thrust bound can produce: ``T / m - g``. Above that the saturation
        would engage on every cycle and the number would stop being a *command shape*
        and become a permanent clamp - the failure mode ``P4-FV9`` and CL-5 both aim at.

        ``g`` is taken from ``environment.gravity_mps2``, never a hard-coded constant:
        the same ``g`` defines the descent-side floor in ``P4-FV9``, so using a different
        value here would make the two bounds inconsistent.

        Skipped when ``max_thrust_N`` is ``null`` (CL-1: unconfigured, not wrong) or when
        the mass/gravity are unusable (already reported by V4/V9).
        """
        if control is None or control.altitude is None:
            return
        max_thrust = control.limits.max_thrust_N
        if max_thrust is None or body.mass_kg <= 0.0 or environment.gravity_mps2 <= 0.0:
            return
        a_max_up = control.altitude.a_max_up_mps2
        if a_max_up <= 0.0:
            # Already reported as a range violation; don't stack a second message.
            return
        ceiling = max_thrust / body.mass_kg - environment.gravity_mps2
        if a_max_up > ceiling:
            violations.append(
                ParamConsistencyError(
                    f"a_max_up_mps2 = {a_max_up!r} exceeds the vehicle's vertical "
                    f"capability max_thrust_N / m - g = {ceiling!r} m/s^2; the bound could "
                    f"never be reached, so it would act as a permanent clamp rather than a "
                    f"command limit (V15 / CL-5)",
                    key_path="control.altitude.a_max_up_mps2",
                )
            )

    # ----------------------------------------------------- simulation params
    def _build_simulation_params(self, mapping: Mapping[str, Any]) -> SimulationParams:
        violations: list[ParamError] = []
        self._reject(violations, mapping, physical_file=False)

        meta_reader = _GroupReader("meta", mapping.get("meta", _MISSING), violations)
        baseline_id = meta_reader.text("baseline_id", rule="V1")

        group = _GroupReader("<root>", mapping, violations)
        dt = group.positive("dt_physics_s", rule="V1")
        control_rate = group.positive("control_rate_hz", rule="V1")
        duration = group.positive("duration_s", rule="V1")
        method_text = group.text("integrator_method", rule="V1")
        fixed_step = group.flag("integrator_fixed_step", rule="V1")
        renormalise = group.flag("renormalise_quaternion", rule="V1")
        warn_threshold = group.positive("quaternion_norm_warn_threshold", rule="V1")
        dtype = group.text("float_dtype", rule="V1")
        seed = group.integer("random_seed", rule="V1")
        forbid_clock = group.flag("forbid_wall_clock", rule="V1")
        log_rate = group.positive("log_rate_hz", rule="V1")
        raw_fields = group.items("log_fields", rule="V1")

        method: IntegratorMethod | None = None
        if method_text is not None:
            try:
                method = IntegratorMethod(method_text)
            except ValueError:
                group.violations.append(
                    ParamValueError(
                        f"unknown integrator {method_text!r}; expected one of "
                        f"{[m.value for m in IntegratorMethod]}",
                        key_path="integrator_method",
                    )
                )
            if method is IntegratorMethod.EULER:
                group.violations.append(
                    ParamConsistencyError(
                        "v1 requires the fixed-step RK4 baseline; explicit Euler is not an "
                        "acceptable default for the frozen model",
                        key_path="integrator_method",
                    )
                )
        if fixed_step is False:
            group.violations.append(
                ParamConsistencyError(
                    "integrator_fixed_step must be True: variable-step solvers are not part of v1",
                    key_path="integrator_fixed_step",
                )
            )
        if renormalise is False:
            group.violations.append(
                ParamConsistencyError(
                    "renormalise_quaternion must be True: the 13-dimensional state carries one "
                    "redundant degree of freedom on S^3 (state_definition.md §2)",
                    key_path="renormalise_quaternion",
                )
            )
        if dtype is not None and dtype != "float64":
            group.violations.append(
                ParamConsistencyError(
                    f"float_dtype must be 'float64' to avoid accumulation error over long runs, "
                    f"got {dtype!r}",
                    key_path="float_dtype",
                )
            )
        if forbid_clock is False:
            group.violations.append(
                ParamConsistencyError(
                    "forbid_wall_clock must be True: simulation time is step_index * dt only",
                    key_path="forbid_wall_clock",
                )
            )
        if seed is not None and seed < 0:
            group.violations.append(
                ParamRangeError("random_seed must be >= 0", key_path="random_seed")
            )
        # A recording rate must not exceed the physics rate it samples.
        physics_rate = (1.0 / dt) if (dt is not None and dt > 0.0) else None
        if physics_rate is not None:
            if control_rate is not None and control_rate > physics_rate + 1e-12:
                group.violations.append(
                    ParamConsistencyError(
                        f"control_rate_hz ({control_rate}) exceeds the physics rate "
                        f"(1/dt = {physics_rate}); a control update cannot be faster than "
                        f"its own step",
                        key_path="control_rate_hz",
                    )
                )
            if log_rate is not None and log_rate > physics_rate + 1e-12:
                group.violations.append(
                    ParamConsistencyError(
                        f"log_rate_hz ({log_rate}) exceeds the physics rate "
                        f"(1/dt = {physics_rate})",
                        key_path="log_rate_hz",
                    )
                )
        fields: tuple[str, ...] = ()
        if raw_fields is not None:
            if not raw_fields:
                group.violations.append(
                    ParamMissingError("log_fields must not be empty", key_path="log_fields")
                )
            for index, entry in enumerate(raw_fields):
                if not isinstance(entry, str):
                    group.violations.append(
                        ParamValueError(
                            "log field name must be a string", key_path=f"log_fields[{index}]"
                        )
                    )
            fields = tuple(str(entry) for entry in raw_fields if isinstance(entry, str))

        if violations:
            raise ParamValidationError(violations)

        assert baseline_id and dt and control_rate and duration and method
        assert warn_threshold and log_rate
        assert seed is not None and dtype
        return SimulationParams(
            baseline_id=baseline_id,
            dt_physics_s=dt,
            control_rate_hz=control_rate,
            duration_s=duration,
            integrator_method=method,
            integrator_fixed_step=bool(fixed_step),
            renormalise_quaternion=bool(renormalise),
            quaternion_norm_warn_threshold=warn_threshold,
            float_dtype=dtype,
            random_seed=seed,
            forbid_wall_clock=bool(forbid_clock),
            log_rate_hz=log_rate,
            log_fields=fields,
        )
