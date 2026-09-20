"""The formal simulation layer (L4) - package root.

ROLE
----
``simulation/`` runs the frozen control chain against a simulated vehicle and produces
reproducible results. It sits **above** the control layer and **below** the experiment
layer, which is the layering ``docs/architecture.md`` §2 already froze:

    L5 experiments/   ->   L4 simulation/   ->   L3 controllers/   ->   L2/L1 core/

so ``simulation`` may depend on ``core`` and on ``controllers``, while **``controllers``
must never depend on ``simulation``** (rules A1/A2). The scheduler calls the controllers;
the controllers do not import the scheduler - being called is not being depended upon.

VERIFICATION IS NOT SIMULATION
------------------------------
``experiments/`` holds the **verification** layer: a minimal harness that closes the loop
through the *true* state with a local RK4 and a hover-thrust shortcut, in order to check
that the frozen design is self-consistent on enumerated cases. This package is the
**formal** layer, and the two are deliberately different things:

* the verification RK4 must **not** be promoted or copied here (D-054① / ``P3B3C-O-1``);
* this package must **not** import ``experiments/``;
* results from one are not evidence about the other.

The reason is independence. The verification layer's value comes from checking the
controllers by a different path; sharing an implementation would let one defect hold in
both places at once. That is precisely the lesson of Phase 4-5, where a 180 degree yaw
error in the outer loop's attitude reference survived the unit tests and was only caught
by the independent closed loop in Phase 4-6.

Frozen by **D-063** (``docs/simulation/phase6_simulation_architecture.md``).

SCOPE OF THIS PHASE (6-1)
-------------------------
Skeleton only: interfaces, data structures and the scheduling mechanism. **No dynamics,
no motor dynamics, no sensor physics, and no controller wiring.** Every module docstring
states what the following phase must fill in.
"""

from __future__ import annotations

from simulation.clock import SimulationClock

__all__ = ["SimulationClock"]
