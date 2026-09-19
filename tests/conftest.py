"""Shared pytest fixtures.

The synthetic parameter data lives in :mod:`tests.fixtures` so that both this file
and the test modules can import it without module-identity ambiguity.
"""

from __future__ import annotations

from typing import Any

import pytest

from core.params import ParamLoader, QuadParams, SimulationParams, load_simulation_params
from tests.fixtures import (
    SYNTHETIC_ARM_LENGTH_M,
    SYNTHETIC_GRAVITY_MPS2,
    SYNTHETIC_KQ_NM_PER_RADPS2,
    SYNTHETIC_KT_N_PER_RADPS2,
    SYNTHETIC_MASS_KG,
    SYNTHETIC_OMEGA_MAX_RADPS,
    synthetic_param_mapping,
)

__all__ = ["synthetic_param_mapping"]


@pytest.fixture
def param_mapping() -> dict[str, Any]:
    """A mutable synthetic parameter mapping (see :mod:`tests.fixtures`)."""
    return synthetic_param_mapping()


@pytest.fixture
def params(param_mapping: dict[str, Any]) -> QuadParams:
    """A validated, frozen parameter set built through the injection path."""
    return ParamLoader().from_mapping(param_mapping)


@pytest.fixture
def simulation_params() -> SimulationParams:
    """The repository's baseline numerical configuration."""
    return load_simulation_params("configs/simulation_params.yaml")


@pytest.fixture
def mass_kg() -> float:
    return SYNTHETIC_MASS_KG


@pytest.fixture
def gravity_mps2() -> float:
    return SYNTHETIC_GRAVITY_MPS2


@pytest.fixture
def arm_length_m() -> float:
    return SYNTHETIC_ARM_LENGTH_M


@pytest.fixture
def thrust_coefficient() -> float:
    return SYNTHETIC_KT_N_PER_RADPS2


@pytest.fixture
def torque_coefficient() -> float:
    return SYNTHETIC_KQ_NM_PER_RADPS2


@pytest.fixture
def omega_max_radps() -> float:
    return SYNTHETIC_OMEGA_MAX_RADPS
