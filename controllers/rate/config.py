"""Numerical-method constants of the rate loop.

WHAT MAY LIVE HERE (and what may not)
-------------------------------------
``docs/control/rate_controller_design.md`` RC-P3 forbids physical and design
values in code: gains, limits and inertia components must arrive by injection.
What remains legitimately in code are **tolerances** - numerical-method constants
that are not properties of the vehicle and not tuning choices. The platform
already has a precedent for centralising one of them:
``core.mixer.ALLOCATION_TOLERANCE_RADPS2`` (clarification CL-3, referenced by
``docs/validation_plan.md`` §3.3).

``epsilon_alpha`` is that same kind of constant, so it is defined once here in
the open, with its reasoning, rather than buried in a comparison.
"""

from __future__ import annotations

__all__ = ["epsilon_alpha"]

#: Tolerance on the SA-3 scale factor when deciding whether the allocator
#: realised the previous request (formula RC-AW2: the gate is open iff
#: ``alpha >= 1 - epsilon_alpha``).
#:
#: WHY A TOLERANCE IS NEEDED AT ALL
#:     ``AllocationResult.status`` is ``"exact"`` iff ``alpha == 1.0``, and the
#:     allocator computes ``alpha`` from a matrix product whose round-off is far
#:     above machine epsilon at realistic magnitudes. Comparing ``alpha >= 1.0``
#:     would therefore classify a request that was realised *to round-off* as
#:     "partially unmet" and freeze the integrator on almost every step, which
#:     turns the anti-windup gate into a permanent integrator lock.
#:
#: VALUE. Deliberately the same order as the allocator's own tolerance and far
#: below any physically meaningful shortfall: a genuine SA-3 scaling that would
#: matter is a multiplicative shortfall (``alpha`` noticeably below one), not a
#: 1e-9 relative one.
#:
#: OWNERSHIP (open item ``P3B1-O-7``). The design document recommends keeping this
#: as an implementation-layer constant, matching the CL-3 precedent. That
#: recommendation is what this module implements; if the project lead instead
#: rules that it belongs in the parameter file, the key would have to be added
#: under ``control.rate`` by ADR (D-049 freezes the current key set), and this
#: constant would be replaced by an injected value.
epsilon_alpha = 1e-9
