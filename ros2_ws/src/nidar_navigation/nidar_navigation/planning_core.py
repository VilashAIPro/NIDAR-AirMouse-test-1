"""Pure-Python obstacle processing and grid-planning algorithms.

This module intentionally has no ROS dependency so algorithms can be unit-tested
outside a sourced ROS 2 environment.
"""
from __future__ import annotations

import heapq
import math
import time
from dataclasses import dataclass
from typing import Iterable, Optional, Sequence


@dataclass(frozen=True)
class Grid:
    """Occupancy grid represented as rows indexed [y][x]; True means blocked."""
    width: int
    height: int
    blocked: tuple[tuple[bool, ...], ...]

    @classmethod
    def from_rows(cls, rows: Sequence[Sequence[bool]]) -> "Grid":
        if not rows or not rows[0]:
            raise ValueError("grid must contain at least one cell")
        width = len(rows[0])
        if any(len(row) != width for row in rows):
            raise ValueError("grid rows must have equal width")
        return cls(width, len(rows), tuple(tuple(bool(v) for v in row) for row in rows))

    def inside(self, cell: tuple[int, int]) -> bool:
        x, y = cell
        return 0 <= x < self.width and 0 <= y < self.height

    def is_blocked(self, cell: tuple[int, int]) -> bool:
        x, y = cell
        return not self.inside(cell) or self.blocked[y][x]


NEIGHBORS = (
    (-1, -1, math.sqrt(2)), (0, -1, 1.0), (1, -1, math.sqrt(2)),
    (-1, 0, 1.0),                         (1, 0, 1.0),
    (-1, 1, math.sqrt(2)),  (0, 1, 1.0),  (1, 1, math.sqrt(2)),
)


def valid_scan_ranges(ranges: Iterable[float], range_min: float,
                      range_max: float) -> list[tuple[int, float]]:
    """Return (index, range) for finite, in-range measurements only."""
    valid = []
    for index, value in enumerate(ranges):
        try:
            distance = float(value)
        except (TypeError, ValueError):
            continue
        if math.isfinite(distance) and range_min <= distance <= range_max:
            valid.append((index, distance))
    return valid


def classify_scan_sectors(ranges: Sequence[float], angle_min: float,
                          angle_increment: float, range_min: float,
                          range_max: float, warning_distance: float = 1.5,
                          critical_distance: float = 0.65,
                          sensor_x: float = 0.0, sensor_y: float = 0.0,
                          sensor_yaw: float = 0.0) -> dict:
    """Summarize LiDAR returns in base_link-relative sectors.

    Sensor extrinsics are expressed in base_link. This prevents assuming the
    LiDAR origin and forward axis exactly match the robot base frame.
    """
    sectors = {
        "front": (-math.radians(22.5), math.radians(22.5)),
        "front_left": (math.radians(22.5), math.radians(67.5)),
        "left": (math.radians(67.5), math.radians(112.5)),
        "front_right": (-math.radians(67.5), -math.radians(22.5)),
        "right": (-math.radians(112.5), -math.radians(67.5)),
    }
    nearest = {name: None for name in sectors}
    points = []
    for index, distance in valid_scan_ranges(ranges, range_min, range_max):
        beam_angle = sensor_yaw + angle_min + index * angle_increment
        x = sensor_x + distance * math.cos(beam_angle)
        y = sensor_y + distance * math.sin(beam_angle)
        robot_distance = math.hypot(x, y)
        angle = math.atan2(y, x)
        # A max-range return means the beam saw no obstacle within range.
        if distance < range_max * 0.995:
            points.append({
                "angle_rad": angle,
                "distance_m": robot_distance,
                "x": x,
                "y": y,
            })
        for name, (low, high) in sectors.items():
            if low <= angle <= high:
                if nearest[name] is None or robot_distance < nearest[name]:
                    nearest[name] = robot_distance
    status = {}
    for name, distance in nearest.items():
        status[name] = (
            "unknown" if distance is None else
            "critical" if distance <= critical_distance else
            "warning" if distance <= warning_distance else "clear"
        )
    return {
        "sectors": {
            name: {"nearest_m": nearest[name], "status": status[name]}
            for name in sectors
        },
        "hazard": any(v in ("critical", "warning") for v in status.values()),
        "critical": any(v == "critical" for v in status.values()),
        "points": points,
        "valid_returns": len(points),
    }


def bresenham(start: tuple[int, int], end: tuple[int, int]) -> list[tuple[int, int]]:
    """Integer grid cells from start to end, inclusive."""
    x0, y0 = start
    x1, y1 = end
    dx, sx = abs(x1 - x0), 1 if x0 < x1 else -1
    dy, sy = -abs(y1 - y0), 1 if y0 < y1 else -1
    error = dx + dy
    cells = []
    while True:
        cells.append((x0, y0))
        if x0 == x1 and y0 == y1:
            break
        twice = 2 * error
        if twice >= dy:
            error += dy
            x0 += sx
        if twice <= dx:
            error += dx
            y0 += sy
    return cells


def build_local_costmap(ranges: Sequence[float], angle_min: float,
                        angle_increment: float, range_min: float,
                        range_max: float, robot_x: float, robot_y: float,
                        robot_yaw: float, width: int = 120, height: int = 120,
                        resolution: float = 0.10, inflation_radius: float = 0.35,
                        sensor_x: float = 0.0, sensor_y: float = 0.0,
                        sensor_yaw: float = 0.0
                        ) -> tuple[list[int], float, float]:
    """Build rolling OccupancyGrid data in a world-aligned frame.

    Returns (row-major data, origin_x, origin_y). -1 unknown, 0 free,
    100 occupied, and 50..99 inflated cost. The grid is centered on the robot.
    """
    if width <= 0 or height <= 0 or resolution <= 0:
        raise ValueError("invalid costmap dimensions or resolution")
    origin_x = robot_x - (width * resolution) / 2.0
    origin_y = robot_y - (height * resolution) / 2.0
    cells = [-1] * (width * height)
    robot_cell = (
        min(width - 1, max(0, int((robot_x - origin_x) / resolution))),
        min(height - 1, max(0, int((robot_y - origin_y) / resolution))),
    )
    cells[robot_cell[1] * width + robot_cell[0]] = 0
    sensor_world_x = (
        robot_x + math.cos(robot_yaw) * sensor_x - math.sin(robot_yaw) * sensor_y
    )
    sensor_world_y = (
        robot_y + math.sin(robot_yaw) * sensor_x + math.cos(robot_yaw) * sensor_y
    )
    sensor_world_yaw = robot_yaw + sensor_yaw
    sensor_cell = (
        int((sensor_world_x - origin_x) / resolution),
        int((sensor_world_y - origin_y) / resolution),
    )
    for gx, gy in bresenham(robot_cell, sensor_cell):
        if 0 <= gx < width and 0 <= gy < height:
            offset = gy * width + gx
            if cells[offset] == -1:
                cells[offset] = 0

    occupied = set()
    for index, distance in valid_scan_ranges(ranges, range_min, range_max):
        angle = sensor_world_yaw + angle_min + index * angle_increment
        hit = distance < range_max * 0.995
        ray_distance = distance if hit else range_max
        end_x = sensor_world_x + ray_distance * math.cos(angle)
        end_y = sensor_world_y + ray_distance * math.sin(angle)
        end_cell = (int((end_x-origin_x)/resolution), int((end_y-origin_y)/resolution))
        ray = bresenham(sensor_cell, end_cell)
        for gx, gy in ray[:-1] if hit else ray:
            if 0 <= gx < width and 0 <= gy < height:
                offset = gy * width + gx
                if cells[offset] == -1:
                    cells[offset] = 0
        if hit and 0 <= end_cell[0] < width and 0 <= end_cell[1] < height:
            occupied.add(end_cell)
    radius_cells = max(0, int(math.ceil(inflation_radius / resolution)))
    for ox, oy in occupied:
        for dy in range(-radius_cells, radius_cells + 1):
            for dx in range(-radius_cells, radius_cells + 1):
                gx, gy = ox + dx, oy + dy
                if not (0 <= gx < width and 0 <= gy < height):
                    continue
                distance = math.hypot(dx, dy) * resolution
                if distance <= inflation_radius:
                    value = 100 if distance <= resolution * 0.5 else max(
                        50, int(100 - 50 * distance / max(inflation_radius, resolution))
                    )
                    offset = gy * width + gx
                    cells[offset] = max(cells[offset], value) if cells[offset] >= 0 else value
    for ox, oy in occupied:
        cells[oy * width + ox] = 100
    return cells, origin_x, origin_y


def occupancy_to_grid(data: Sequence[int], width: int, height: int,
                      occupied_threshold: int = 65,
                      unknown_is_blocked: bool = True) -> Grid:
    if len(data) != width * height:
        raise ValueError("occupancy data length does not match dimensions")
    rows = []
    for y in range(height):
        row = []
        for x in range(width):
            value = int(data[y * width + x])
            row.append(value < 0 and unknown_is_blocked or value >= occupied_threshold)
        rows.append(row)
    return Grid.from_rows(rows)


def _neighbors(grid: Grid, cell: tuple[int, int]):
    x, y = cell
    for dx, dy, cost in NEIGHBORS:
        nxt = (x + dx, y + dy)
        if grid.is_blocked(nxt):
            continue
        if dx and dy and (grid.is_blocked((x + dx, y)) or grid.is_blocked((x, y + dy))):
            continue
        yield nxt, cost


def heuristic(a: tuple[int, int], b: tuple[int, int]) -> float:
    dx, dy = abs(a[0]-b[0]), abs(a[1]-b[1])
    return max(dx, dy) + (math.sqrt(2)-1) * min(dx, dy)


def reconstruct(came_from: dict, current: tuple[int, int]) -> list[tuple[int, int]]:
    path = [current]
    while current in came_from:
        current = came_from[current]
        path.append(current)
    path.reverse()
    return path


def astar(grid: Grid, start: tuple[int, int], goal: tuple[int, int]):
    return _best_first(grid, start, goal, use_heuristic=True)


def dijkstra(grid: Grid, start: tuple[int, int], goal: tuple[int, int]):
    return _best_first(grid, start, goal, use_heuristic=False)


def _best_first(grid: Grid, start, goal, use_heuristic: bool):
    if grid.is_blocked(start) or grid.is_blocked(goal):
        return []
    queue = [(heuristic(start, goal) if use_heuristic else 0.0, 0.0, start)]
    came, costs = {}, {start: 0.0}
    while queue:
        _, cost, current = heapq.heappop(queue)
        if cost != costs.get(current):
            continue
        if current == goal:
            return reconstruct(came, current)
        for nxt, step in _neighbors(grid, current):
            new_cost = cost + step
            if new_cost < costs.get(nxt, math.inf):
                costs[nxt] = new_cost
                came[nxt] = current
                priority = new_cost + (heuristic(nxt, goal) if use_heuristic else 0.0)
                heapq.heappush(queue, (priority, new_cost, nxt))
    return []


def line_of_sight(grid: Grid, a: tuple[int, int], b: tuple[int, int]) -> bool:
    cells = bresenham(a, b)
    if any(grid.is_blocked(cell) for cell in cells):
        return False
    # Reject diagonal corner cutting: both side-adjacent cells must be free.
    for first, second in zip(cells, cells[1:]):
        dx, dy = second[0] - first[0], second[1] - first[1]
        if dx and dy:
            side_a = (first[0] + dx, first[1])
            side_b = (first[0], first[1] + dy)
            if grid.is_blocked(side_a) or grid.is_blocked(side_b):
                return False
    return True


def path_clearance_cells(grid: Grid, path: Sequence[tuple[int, int]]) -> float:
    """Minimum Euclidean clearance from a path cell to a blocked grid cell."""
    obstacles = [
        (x, y)
        for y in range(grid.height)
        for x in range(grid.width)
        if grid.blocked[y][x]
    ]
    if not path:
        return 0.0
    if not obstacles:
        return float(max(grid.width, grid.height))
    return min(
        math.hypot(px - ox, py - oy)
        for px, py in path
        for ox, oy in obstacles
    )


def theta_star(grid: Grid, start: tuple[int, int], goal: tuple[int, int]):
    if grid.is_blocked(start) or grid.is_blocked(goal):
        return []
    g = {start: 0.0}
    parent = {start: start}
    queue = [(heuristic(start, goal), start)]
    closed = set()
    while queue:
        _, current = heapq.heappop(queue)
        if current in closed:
            continue
        if current == goal:
            path = [goal]
            while path[-1] != start:
                path.append(parent[path[-1]])
            return list(reversed(path))
        closed.add(current)
        for nxt, step in _neighbors(grid, current):
            par = parent[current]
            if line_of_sight(grid, par, nxt):
                candidate_parent = par
                candidate = g[par] + math.dist(par, nxt)
            else:
                candidate_parent = current
                candidate = g[current] + step
            if candidate < g.get(nxt, math.inf):
                g[nxt] = candidate
                parent[nxt] = candidate_parent
                heapq.heappush(queue, (candidate + heuristic(nxt, goal), nxt))
    return []


class DStarLite:
    """D* Lite shortest-path search with incremental cell-cost updates."""
    def __init__(self, grid: Grid, start: tuple[int, int], goal: tuple[int, int]):
        self.grid, self.start, self.last_start, self.goal = grid, start, start, goal
        self.km = 0.0
        self.g, self.rhs = {}, {goal: 0.0}
        self.queue = []
        self.serial = 0
        self._push(goal)

    def _value(self, table, cell):
        return table.get(cell, math.inf)

    def _key(self, cell):
        value = min(self._value(self.g, cell), self._value(self.rhs, cell))
        return (value + heuristic(self.start, cell) + self.km, value)

    def _push(self, cell):
        self.serial += 1
        heapq.heappush(self.queue, (self._key(cell), self.serial, cell))

    def _top_key(self):
        while self.queue:
            key, _, cell = self.queue[0]
            current = self._key(cell)
            if key != current or self._value(self.g, cell) == self._value(self.rhs, cell):
                heapq.heappop(self.queue)
                continue
            return key
        return (math.inf, math.inf)

    def _update_vertex(self, cell):
        if cell != self.goal:
            best = math.inf
            if not self.grid.is_blocked(cell):
                for nxt, cost in _neighbors(self.grid, cell):
                    best = min(best, cost + self._value(self.g, nxt))
            self.rhs[cell] = best
        if self._value(self.g, cell) != self._value(self.rhs, cell):
            self._push(cell)

    def compute_shortest_path(self):
        guard = self.grid.width * self.grid.height * 20
        while (self._top_key() < self._key(self.start) or
               self._value(self.rhs, self.start) != self._value(self.g, self.start)):
            if guard <= 0:
                return False
            guard -= 1
            old_key, _, u = heapq.heappop(self.queue)
            new_key = self._key(u)
            if old_key < new_key:
                self._push(u)
            elif self._value(self.g, u) > self._value(self.rhs, u):
                self.g[u] = self._value(self.rhs, u)
                for pred, _ in _neighbors(self.grid, u):
                    self._update_vertex(pred)
            else:
                self.g[u] = math.inf
                self._update_vertex(u)
                for pred, _ in _neighbors(self.grid, u):
                    self._update_vertex(pred)
        return math.isfinite(self._value(self.g, self.start))

    def plan(self):
        if self.grid.is_blocked(self.start) or self.grid.is_blocked(self.goal):
            return []
        if not self.compute_shortest_path():
            return []
        path, current, seen = [self.start], self.start, {self.start}
        for _ in range(self.grid.width * self.grid.height):
            if current == self.goal:
                return path
            choices = [
                (cost + self._value(self.g, nxt), nxt)
                for nxt, cost in _neighbors(self.grid, current)
            ]
            if not choices:
                return []
            _, nxt = min(choices)
            if nxt in seen:
                return []
            path.append(nxt)
            seen.add(nxt)
            current = nxt
        return []

    def update_grid(self, grid: Grid, new_start: Optional[tuple[int, int]] = None):
        old = self.grid
        changed = []
        for y in range(min(old.height, grid.height)):
            for x in range(min(old.width, grid.width)):
                cell = (x, y)
                if old.is_blocked(cell) != grid.is_blocked(cell):
                    changed.append(cell)
        self.grid = grid
        if new_start is not None and new_start != self.start:
            self.km += heuristic(self.last_start, new_start)
            self.last_start = self.start = new_start
        for cell in changed:
            self._update_vertex(cell)
            for pred, _ in _neighbors(grid, cell):
                self._update_vertex(pred)


def plan_with_metrics(grid: Grid, start, goal, algorithm: str,
                      dstar_planner: Optional[DStarLite] = None) -> dict:
    started = time.perf_counter()
    name = algorithm.lower().replace("-", "_").replace(" ", "_")
    if name in ("astar", "a_star", "a*"):
        path = astar(grid, start, goal)
        label = "A*"
    elif name in ("dijkstra",):
        path = dijkstra(grid, start, goal)
        label = "Dijkstra"
    elif name in ("theta", "theta_star", "theta*"):
        path = theta_star(grid, start, goal)
        label = "Theta*"
    elif name in ("dstar_lite", "d_star_lite", "d*_lite", "d*lite", "d* lite"):
        if (
            dstar_planner is None
            or dstar_planner.goal != goal
            or dstar_planner.grid.width != grid.width
            or dstar_planner.grid.height != grid.height
        ):
            dstar_planner = DStarLite(grid, start, goal)
        else:
            dstar_planner.update_grid(grid, new_start=start)
        path = dstar_planner.plan()
        label = "D* Lite"
    else:
        raise ValueError(f"unknown planner: {algorithm}")
    elapsed = (time.perf_counter() - started) * 1000.0
    length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
    turns = 0
    for i in range(2, len(path)):
        d1 = (path[i-1][0]-path[i-2][0], path[i-1][1]-path[i-2][1])
        d2 = (path[i][0]-path[i-1][0], path[i][1]-path[i-1][1])
        turns += d1 != d2
    return {"algorithm": label, "path": path, "planning_ms": elapsed,
            "replanning_ms": elapsed, "path_length_cells": length,
            "clearance_cells": path_clearance_cells(grid, path),
            "turns": turns, "valid": bool(path) and
            all(not grid.is_blocked(c) for c in path) and
            all(line_of_sight(grid, a, b) for a, b in zip(path, path[1:])),
            "planner_instance": dstar_planner if label == "D* Lite" else None}


def adaptive_plan(grid: Grid, start, goal, preferred: str = "D* Lite",
                  dstar_planner: Optional[DStarLite] = None,
                  evaluate_all: bool = True) -> dict:
    """Select validated planners; optionally stop at the first valid candidate."""
    candidates = [preferred, "Theta*", "A*", "Dijkstra"]
    results = []
    seen = set()
    persistent_dstar = dstar_planner
    for candidate in candidates:
        key = candidate.lower()
        if key in seen:
            continue
        seen.add(key)
        result = plan_with_metrics(
            grid, start, goal, candidate,
            dstar_planner=persistent_dstar if candidate == preferred else None,
        )
        if candidate == preferred and result.get("planner_instance") is not None:
            persistent_dstar = result["planner_instance"]
        if result["valid"]:
            results.append(result)
            if not evaluate_all:
                break
    if not results:
        return {
            "algorithm": "NONE", "path": [], "valid": False,
            "planner_instance": persistent_dstar,
        }
    # Prefer shorter safe routes, then lower latency, then fewer turns.
    selected = min(results, key=lambda r: (
        r["path_length_cells"], -r["clearance_cells"],
        r["planning_ms"], r["turns"]
    ))
    selected["planner_instance"] = persistent_dstar
    return selected


def validate_path(grid: Grid, path: Sequence[tuple[int, int]]) -> tuple[bool, str]:
    if not path:
        return False, "empty_path"
    if any(grid.is_blocked(cell) for cell in path):
        return False, "path_intersects_blocked_or_unknown_cell"
    for a, b in zip(path, path[1:]):
        if not line_of_sight(grid, a, b):
            return False, "path_segment_not_collision_free"
    return True, "safe"
