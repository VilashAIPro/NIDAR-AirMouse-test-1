"""Pure mission-planning helpers; no ROS imports are required for testing."""
from __future__ import annotations

from collections import deque
import math
from typing import Optional, Sequence


def world_to_grid(
    x: float, y: float, origin_x: float, origin_y: float,
    origin_yaw: float, resolution: float,
) -> tuple[int, int]:
    """Convert a world point into an OccupancyGrid cell."""
    if resolution <= 0 or not all(math.isfinite(v) for v in (x, y, origin_x, origin_y, origin_yaw, resolution)):
        raise ValueError("world/grid coordinates and resolution must be finite; resolution must be positive")
    dx, dy = x - origin_x, y - origin_y
    c, s = math.cos(origin_yaw), math.sin(origin_yaw)
    local_x = c * dx + s * dy
    local_y = -s * dx + c * dy
    return math.floor(local_x / resolution), math.floor(local_y / resolution)


def grid_to_world(
    gx: int, gy: int, origin_x: float, origin_y: float,
    origin_yaw: float, resolution: float,
) -> tuple[float, float]:
    """Convert the centre of an OccupancyGrid cell into world coordinates."""
    local_x = (gx + 0.5) * resolution
    local_y = (gy + 0.5) * resolution
    c, s = math.cos(origin_yaw), math.sin(origin_yaw)
    return (
        origin_x + c * local_x - s * local_y,
        origin_y + s * local_x + c * local_y,
    )


def find_nearest_frontier(
    data: Sequence[int], width: int, height: int, resolution: float,
    origin_x: float, origin_y: float, origin_yaw: float,
    robot_x: float, robot_y: float, occupied_threshold: int = 65,
    min_unknown_neighbors: int = 2, min_distance_cells: int = 2,
) -> Optional[dict]:
    """Find a reachable free frontier cell nearest to the robot.

    Unknown cells are never traversed. A frontier is a known free cell with
    adjacent unknown space. Returns the target cell centre in the map frame.
    """
    if width <= 0 or height <= 0 or resolution <= 0:
        raise ValueError("invalid occupancy grid dimensions or resolution")
    if not all(math.isfinite(v) for v in (
        resolution, origin_x, origin_y, origin_yaw, robot_x, robot_y
    )):
        raise ValueError("occupancy grid and robot coordinates must be finite")
    if len(data) != width * height:
        raise ValueError("occupancy data length does not match dimensions")

    start = world_to_grid(
        robot_x, robot_y, origin_x, origin_y, origin_yaw, resolution
    )
    sx, sy = start
    if not (0 <= sx < width and 0 <= sy < height):
        return None

    def value(cell):
        x, y = cell
        return int(data[y * width + x])

    def is_free(cell):
        if not (0 <= cell[0] < width and 0 <= cell[1] < height):
            return False
        v = value(cell)
        return 0 <= v < occupied_threshold

    if not is_free(start):
        # A robot pose may fall on a partially unknown map cell. Find a nearby
        # known-free seed without ever treating unknown cells as traversable.
        seeds = []
        for radius in range(1, 6):
            for dy in range(-radius, radius + 1):
                for dx in range(-radius, radius + 1):
                    cell = (sx + dx, sy + dy)
                    if is_free(cell):
                        seeds.append((dx * dx + dy * dy, cell))
            if seeds:
                break
        if not seeds:
            return None
        start = min(seeds)[1]

    # 4-connected reachability is conservative and avoids diagonal corner cuts.
    queue = deque([(start, 0)])
    visited = {start}
    reachable = []
    while queue:
        cell, distance = queue.popleft()
        x, y = cell
        unknown_neighbors = 0
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1),
                       (1, 1), (1, -1), (-1, 1), (-1, -1)):
            nx, ny = x + dx, y + dy
            if 0 <= nx < width and 0 <= ny < height and value((nx, ny)) < 0:
                unknown_neighbors += 1
        if unknown_neighbors >= min_unknown_neighbors and distance >= min_distance_cells:
            wx, wy = grid_to_world(
                x, y, origin_x, origin_y, origin_yaw, resolution
            )
            reachable.append((distance, -unknown_neighbors, x, y, wx, wy))

        for nxt in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
            if nxt not in visited and is_free(nxt):
                visited.add(nxt)
                queue.append((nxt, distance + 1))

    if not reachable:
        return None
    distance, negative_gain, gx, gy, wx, wy = min(reachable)
    return {
        "x": wx,
        "y": wy,
        "cell": (gx, gy),
        "distance_cells": distance,
        "unknown_neighbors": -negative_gain,
    }



def transition_mission_state(
    phase: str, resume_phase: str, command: str,
    sensors_fresh: bool, home_available: bool,
) -> tuple[str, str, bool, str, str]:
    """Pure command transition used by the ROS mission manager."""
    command = command.strip().lower()

    if command == "pre_flight":
        next_phase = "ready" if sensors_fresh and home_available else "preflight"
        reason = "preflight_passed" if next_phase == "ready" else "waiting_for_sensor_data"
        message = (
            "Software pre-flight checks passed."
            if next_phase == "ready"
            else "Waiting for fresh map, LiDAR and odometry data."
        )
        return next_phase, resume_phase, True, reason, message

    if command == "start_mission":
        if phase != "ready":
            return phase, resume_phase, False, "preflight_required", "Software pre-flight must pass before search can start."
        return "searching", resume_phase, True, "search_started", "Frontier-search goal planning started; no motor commands are issued."

    if command == "pause":
        if phase not in {"searching", "returning"}:
            return phase, resume_phase, False, "mission_not_active", "Mission is not active."
        return "paused", phase, True, "operator_pause", "Mission goal planning paused."

    if command == "resume":
        if phase not in {"paused", "hold"}:
            return phase, resume_phase, False, "mission_not_paused", "Mission is not paused."
        if not sensors_fresh:
            return phase, resume_phase, False, "stale_inputs", "Cannot resume: map, LiDAR or odometry data is stale."
        return resume_phase, resume_phase, True, "operator_resume", "Mission goal planning resumed."

    if command == "return_to_exit":
        if not home_available:
            return phase, resume_phase, False, "entry_pose_missing", "Entry/exit pose has not been recorded."
        return "returning", resume_phase, True, "return_requested", "Return-to-entry/exit goal requested; vehicle actuation is not connected."

    if command == "emergency_stop":
        next_resume = (
            phase if phase in {"searching", "returning", "ready", "preflight", "standby"}
            else "searching"
        )
        return "emergency", next_resume, True, "operator_software_hold", "Software mission hold active. This does not stop motors."

    if command == "emergency_reset":
        if phase != "emergency":
            return phase, resume_phase, False, "hold_not_active", "Software emergency hold is not active."
        return "paused", resume_phase, True, "hold_cleared_manual_resume_required", "Software hold cleared; manual resume is required."

    if command == "reset_session":
        return "standby", "searching", True, "session_reset", "Mission session reset; a new entry pose will be recorded."

    return phase, resume_phase, False, "unsupported_command", f"Unsupported command: {command}. No flight-controller commands are available."
