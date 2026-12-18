import math

from nidar_navigation.planning_core import (
    Grid, DStarLite, adaptive_plan, astar, bresenham, build_local_costmap,
    classify_scan_sectors, dijkstra, occupancy_to_grid, theta_star,
    validate_path,
)


def open_grid(width=12, height=10):
    return Grid.from_rows([[False] * width for _ in range(height)])


def test_scan_filters_invalid_and_classifies_front_obstacle():
    ranges = [float("inf")] * 360
    ranges[180] = 0.4  # angle -pi + 180 degrees = front
    result = classify_scan_sectors(
        ranges, -math.pi, math.radians(1), 0.1, 8.0
    )
    assert result["valid_returns"] == 1
    assert result["sectors"]["front"]["status"] == "critical"
    assert result["critical"] is True


def test_bresenham_includes_endpoints():
    cells = bresenham((0, 0), (4, 2))
    assert cells[0] == (0, 0)
    assert cells[-1] == (4, 2)


def test_costmap_marks_obstacle_and_inflation():
    ranges = [float("inf")] * 360
    ranges[180] = 1.0
    data, ox, oy = build_local_costmap(
        ranges, -math.pi, math.radians(1), 0.1, 8.0,
        0.0, 0.0, 0.0, width=40, height=40,
        resolution=0.1, inflation_radius=0.3,
    )
    assert len(data) == 1600
    assert max(data) == 100
    assert any(50 <= value < 100 for value in data)
    assert ox == -2.0 and oy == -2.0


def test_astar_dijkstra_and_theta_find_paths():
    grid = open_grid()
    start, goal = (1, 1), (10, 8)
    for planner in (astar, dijkstra, theta_star):
        path = planner(grid, start, goal)
        assert path[0] == start and path[-1] == goal
        assert validate_path(grid, path)[0]


def test_all_planners_route_around_wall():
    rows = [[False] * 12 for _ in range(10)]
    for y in range(1, 9):
        rows[y][6] = True
    rows[5][6] = False
    grid = Grid.from_rows(rows)
    start, goal = (2, 5), (9, 5)
    outputs = [
        astar(grid, start, goal),
        dijkstra(grid, start, goal),
        theta_star(grid, start, goal),
        DStarLite(grid, start, goal).plan(),
    ]
    for path in outputs:
        assert path
        assert path[0] == start and path[-1] == goal
        assert validate_path(grid, path)[0]


def test_dstar_lite_replans_after_new_obstacle():
    initial = open_grid(10, 8)
    planner = DStarLite(initial, (1, 3), (8, 3))
    first = planner.plan()
    assert first
    rows = [[False] * 10 for _ in range(8)]
    for y in range(8):
        rows[y][4] = True
    rows[0][4] = False
    updated = Grid.from_rows(rows)
    planner.update_grid(updated)
    second = planner.plan()
    assert second
    assert validate_path(updated, second)[0]


def test_unknown_cells_are_blocked_by_default():
    grid = occupancy_to_grid([0, -1, 0, 100], 2, 2)
    assert not grid.is_blocked((0, 0))
    assert grid.is_blocked((1, 0))
    assert grid.is_blocked((1, 1))


def test_blocked_goal_and_empty_path_rejected():
    grid = Grid.from_rows([[False, True], [False, False]])
    assert astar(grid, (0, 0), (1, 0)) == []
    assert validate_path(grid, [])[0] is False


def test_adaptive_selector_returns_only_validated_path():
    result = adaptive_plan(open_grid(), (0, 0), (11, 9))
    assert result["valid"]
    assert result["algorithm"] in {"D* Lite", "Theta*", "A*", "Dijkstra"}


def test_max_range_measurements_are_free_space_not_obstacle_points():
    result = classify_scan_sectors(
        [8.0] * 360, -math.pi, math.radians(1), 0.1, 8.0
    )
    assert result["valid_returns"] == 0
    assert result["sectors"]["front"]["status"] == "clear"


def test_theta_star_does_not_cut_diagonal_obstacle_corners():
    rows = [
        [False, True],
        [True, False],
    ]
    grid = Grid.from_rows(rows)
    assert theta_star(grid, (0, 0), (1, 1)) == []


def test_adaptive_planner_reports_finite_clearance_in_empty_map():
    result = adaptive_plan(open_grid(), (0, 0), (11, 9))
    assert math.isfinite(result["clearance_cells"])



def test_scan_sensor_extrinsics_are_applied_in_base_link():
    ranges = [float("inf")] * 360
    ranges[0] = 1.0
    result = classify_scan_sectors(
        ranges, -math.pi, math.radians(1), 0.1, 8.0,
        sensor_x=0.2, sensor_y=0.0, sensor_yaw=0.0,
    )
    point = result["points"][0]
    assert math.isclose(point["x"], -0.8, abs_tol=1e-6)
    assert math.isclose(point["distance_m"], 0.8, abs_tol=1e-6)


def test_costmap_uses_lidar_sensor_offset():
    ranges = [float("inf")] * 360
    ranges[0] = 1.0
    data, ox, oy = build_local_costmap(
        ranges, -math.pi, math.radians(1), 0.1, 8.0,
        0.0, 0.0, 0.0, width=40, height=40,
        resolution=0.1, inflation_radius=0.2,
        sensor_x=0.2,
    )
    # Robot at the centre, sensor 20 cm to the right, hit one metre left of sensor.
    obstacle_x = int((-0.8 - ox) / 0.1)
    obstacle_y = int((math.sin(-math.pi) - oy) / 0.1)
    assert data[obstacle_y * 40 + obstacle_x] == 100



def test_adaptive_plan_retains_incremental_dstar_instance():
    grid = open_grid(10, 8)
    first = adaptive_plan(grid, (1, 3), (8, 3))
    planner = first["planner_instance"]
    assert isinstance(planner, DStarLite)
    rows = [[False] * 10 for _ in range(8)]
    for y in range(8):
        rows[y][5] = True
    rows[0][5] = False
    updated = Grid.from_rows(rows)
    second = adaptive_plan(updated, (2, 3), (8, 3), dstar_planner=planner)
    assert second["planner_instance"] is planner
    assert second["valid"]
    assert validate_path(updated, second["path"])[0]



def test_adaptive_planner_can_stop_after_first_valid_preferred_candidate():
    result = adaptive_plan(
        open_grid(), (1, 1), (10, 8), preferred="A*", evaluate_all=False
    )
    assert result["valid"]
    assert result["algorithm"] == "A*"
