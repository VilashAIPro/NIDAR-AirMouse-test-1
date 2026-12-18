import math

import pytest

from nidar_mission.mission_core import (
    find_nearest_frontier, grid_to_world, world_to_grid,
    transition_mission_state,
)


def test_grid_world_round_trip_with_rotated_origin():
    x, y = grid_to_world(3, 4, 2.0, -1.0, math.pi / 2, 0.5)
    gx, gy = world_to_grid(x, y, 2.0, -1.0, math.pi / 2, 0.5)
    assert (gx, gy) == (3, 4)


def test_frontier_selects_reachable_free_cell_adjacent_to_unknown():
    width, height = 7, 5
    data = [100] * (width * height)
    # A horizontal free corridor from the robot to an unknown boundary.
    for x in range(1, 6):
        data[2 * width + x] = 0
    for x in range(1, 6):
        data[1 * width + x] = -1
    result = find_nearest_frontier(
        data, width, height, 1.0, 0.0, 0.0, 0.0,
        robot_x=0.5, robot_y=2.5, min_unknown_neighbors=1,
    )
    assert result is not None
    assert result["cell"][0] >= 2
    assert result["unknown_neighbors"] >= 1


def test_frontier_does_not_cross_unknown_cells():
    width, height = 5, 3
    data = [100] * (width * height)
    data[1 * width + 1] = 0
    data[1 * width + 2] = -1
    data[1 * width + 3] = 0
    result = find_nearest_frontier(
        data, width, height, 1.0, 0.0, 0.0, 0.0,
        robot_x=1.5, robot_y=1.5, min_unknown_neighbors=1, min_distance_cells=0,
    )
    assert result is not None
    assert result["cell"] == (1, 1)


def test_no_frontier_returns_none():
    data = [0] * 25
    result = find_nearest_frontier(
        data, 5, 5, 0.2, 0.0, 0.0, 0.0,
        robot_x=0.5, robot_y=0.5,
    )
    assert result is None


def test_frontier_rejects_bad_grid_shape():
    with pytest.raises(ValueError):
        find_nearest_frontier(
            [0, 0], 2, 2, 1.0, 0.0, 0.0, 0.0, 0.5, 0.5
        )



def test_preflight_and_search_transitions_require_readiness():
    phase, resume, accepted, _, _ = transition_mission_state(
        "standby", "searching", "start_mission", True, True
    )
    assert not accepted
    assert phase == "standby"

    phase, resume, accepted, _, _ = transition_mission_state(
        "standby", "searching", "pre_flight", True, True
    )
    assert accepted and phase == "ready"
    phase, resume, accepted, _, _ = transition_mission_state(
        phase, resume, "start_mission", True, True
    )
    assert accepted and phase == "searching"


def test_pause_resume_and_emergency_hold_transitions():
    phase, resume, accepted, _, _ = transition_mission_state(
        "searching", "searching", "pause", True, True
    )
    assert accepted and phase == "paused" and resume == "searching"
    phase, resume, accepted, _, _ = transition_mission_state(
        phase, resume, "resume", False, True
    )
    assert not accepted and phase == "paused"
    phase, resume, accepted, _, _ = transition_mission_state(
        phase, resume, "resume", True, True
    )
    assert accepted and phase == "searching"
    phase, resume, accepted, _, message = transition_mission_state(
        phase, resume, "emergency_stop", True, True
    )
    assert accepted and phase == "emergency"
    assert "does not stop motors" in message.lower()


def test_return_requires_recorded_home_and_landing_is_unsupported():
    phase, resume, accepted, _, _ = transition_mission_state(
        "searching", "searching", "return_to_exit", True, False
    )
    assert not accepted and phase == "searching"
    phase, resume, accepted, _, _ = transition_mission_state(
        "searching", "searching", "return_to_exit", True, True
    )
    assert accepted and phase == "returning"
    phase, resume, accepted, reason, _ = transition_mission_state(
        phase, resume, "land", True, True
    )
    assert not accepted and reason == "unsupported_command"



def test_emergency_hold_preserves_preflight_ready_state():
    phase, resume, accepted, _, _ = transition_mission_state(
        "ready", "searching", "emergency_stop", True, True
    )
    assert accepted and phase == "emergency" and resume == "ready"
    phase, resume, accepted, _, _ = transition_mission_state(
        phase, resume, "emergency_reset", True, True
    )
    assert accepted and phase == "paused"
    phase, resume, accepted, _, _ = transition_mission_state(
        phase, resume, "resume", True, True
    )
    assert accepted and phase == "ready"



def test_grid_conversion_rejects_non_finite_coordinates():
    with pytest.raises(ValueError):
        world_to_grid(float("nan"), 0.0, 0.0, 0.0, 0.0, 0.1)
