"""Input contracts for the inner control loops (Phase 3B).

This package holds the **controller input objects** - the data the controllers
consume but do not own. It deliberately contains no controller logic itself.

SCOPE (why these live in ``controllers/`` and not in ``core/``)
--------------------------------------------------------------
``core/`` is the physics kernel: state, dynamics, motor model, mixer. The objects
here describe *what a controller is told*, which is a control-layer concern:

* :class:`AllocationFeedback` - the anti-windup channel from ``core/mixer`` to
  ``controllers/rate`` (ruling D-034 / AS-5, formula X-25 of
  ``docs/theory/mixer_model.md`` §6.5.2).
* :class:`AttitudeCommand` - the output of ``controllers/attitude`` and the
  reference input of ``controllers/rate`` (ruling D-041 / AT-I1).
* :class:`AttitudeReference` - the attitude loop's *input*: the desired trajectory,
  carrying the reference quaternion the command deliberately does not have
  (Phase 3A §3.2 / AT-I4).
* :class:`ControllerPipeline` - the **call boundary** of the inner loops: attitude
  then rate, once per control cycle (Phase 3B-3b-3). Orchestration only; it adds no
  control law and holds no state.

DEPENDENCY RULE (D-038 / architecture rule A4)
---------------------------------------------
Nothing in this package reads a file, and nothing here imports the parameter
loader or the dynamics module. Values arrive by injection, and the types below
carry no configuration at all.
"""

from __future__ import annotations

from controllers.pipeline import ControllerPipeline, ControlStep, PipelineStepError
from controllers.reference import AllocationFeedback, AttitudeCommand, AttitudeReference

__all__ = [
    "AllocationFeedback",
    "AttitudeCommand",
    "AttitudeReference",
    "ControlStep",
    "ControllerPipeline",
    "PipelineStepError",
]
