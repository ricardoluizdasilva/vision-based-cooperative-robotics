"""Offline safety guard integration tests."""

from unittest.mock import Mock, create_autospec

import pytest

from src.communication.autonomous_mission_authorization import (
    AutonomousMissionAuthorization,
)
from src.communication.autonomous_mission_safety_guard import (
    AutonomousMissionSafetyGuard,
)
from src.communication.navigation_executor_state import (
    NavigationExecutorState,
)
from src.communication.navigation_safety_bridge import (
    NavigationSafetyBridge,
)


@pytest.fixture
def components():

    authorization = AutonomousMissionAuthorization()

    bridge = create_autospec(
        NavigationSafetyBridge,
        instance=True,
    )

    executor_state = create_autospec(
        NavigationExecutorState,
        instance=True,
    )

    executor_state.bridge = bridge

    executor_state.read.return_value = {
        "healthy": True,
        "state": "DISARMED",
        "disarmed": True,
        "stopped": True,
        "fault_reason": None,
    }

    return authorization, executor_state, bridge


def test_invalid_authorization_rejected(components):

    _, executor_state, bridge = components

    with pytest.raises(TypeError):
        AutonomousMissionSafetyGuard(
            Mock(),
            executor_state,
            bridge,
        )


def test_physical_operations_absent():

    assert not hasattr(
        AutonomousMissionSafetyGuard,
        "arm",
    )

    assert not hasattr(
        AutonomousMissionSafetyGuard,
        "move",
    )

    assert not hasattr(
        AutonomousMissionSafetyGuard,
        "reset",
    )


def test_initial_model_has_no_physical_authorization(
    components,
):

    authorization, _, _ = components

    state = authorization.status()

    assert state["physical_motion_enabled"] is False
    assert state["navigation_authorized"] is False
