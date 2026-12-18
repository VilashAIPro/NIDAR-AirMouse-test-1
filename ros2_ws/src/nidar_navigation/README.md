# NIDAR AirMouse obstacle management and navigation

## Scope and safety boundary

This package provides LiDAR obstacle-sector detection, a rolling local
occupancy grid, advisory obstacle-avoidance recommendations, grid path
planning and an independent path validator. It does **not** publish motor or
flight-controller commands.

`/nidar/path_valid` is a software path-validation result, not flight
authorization. A false result means HOLD. A true result does not prove that
the vehicle can safely execute the path.

## ROS graph

| Node / executable | Subscriptions | Publications |
|---|---|---|
| `obstacle_detector` | `/scan`, TF from scan frame to `base_link` | `/nidar/obstacles` (`std_msgs/String`, JSON), `/nidar/proximity_warning` (`std_msgs/Bool`) |
| `local_costmap` | `/scan`, `/odom`, TF from scan frame to `base_link` | `/nidar/local_costmap` (`nav_msgs/OccupancyGrid`) |
| `obstacle_avoidance` | `/nidar/obstacles` | `/nidar/avoidance/recommendation` (`std_msgs/String`, JSON) |
| `adaptive_navigation` | `/nidar/local_costmap`, `/odom`, `/nidar/goal`, TF between goal and costmap frames | `/nidar/planned_path` (`nav_msgs/Path`), `/nidar/planner/status` (`std_msgs/String`, JSON) |
| `safety_validator` | `/nidar/local_costmap`, `/scan`, `/odom`, `/nidar/planned_path` | `/nidar/path_valid` (`std_msgs/Bool`), `/nidar/safety_status` (`std_msgs/String`, JSON) |

## Coordinate and occupancy conventions

- Costmap frame: `/odom` header frame (normally `odom`).
- The rolling local costmap is world-axis aligned and centered on the current
  odometry position.
- Grid data is ROS row-major: `data[y * width + x]`; row zero is the lower
  (minimum-y) row.
- Grid origin is the lower-left world coordinate; local-costmap origin
  orientation is identity.
- Values: `-1` unknown, `0` free, `50..99` inflated clearance cost, `100`
  occupied obstacle.
- Unknown and values `>= 50` are treated as blocked.
- A valid TF from `base_link` to the actual LiDAR frame is required. The
  detector and local costmap apply that sensor translation and yaw. If the
  transform is unavailable, sectors are marked unknown and costmap publication
  is skipped.
- Mission goals may arrive in the SLAM `map` frame; the adaptive planner
  transforms the goal and odometry pose into the local-costmap frame.

## Algorithms

`planning_core.py` is ROS-independent and includes:

- A* and Dijkstra on an 8-connected grid with diagonal corner-cut prevention.
- Theta* with line-of-sight checks.
- D* Lite with `g`, `rhs`, `km`, a priority queue and changed-cell updates.
- Persistent D* Lite planner reuse across ROS map updates when the goal and
  grid dimensions remain stable.
- Deterministic adaptive candidate selection; the preferred planner is tried
  first and fallback planners run only if it cannot produce a validated path.
  Metrics include path length, clearance, turns and planning time.

## Launch

After building and sourcing the workspace:

```bash
ros2 launch nidar_navigation nidar_obstacle_navigation.launch.py
```

This launch starts navigation nodes only. Start LiDAR/odometry and SLAM
separately, or use the combined software-only launch:

```bash
ros2 launch nidar_bringup nidar_bringup.launch.py
```

A test goal can be published in the SLAM map frame:

```bash
ros2 topic pub --once /nidar/goal geometry_msgs/msg/PoseStamped \
"{header: {frame_id: map}, pose: {position: {x: 2.0, y: 2.0}, orientation: {w: 1.0}}}"
```

Choose a goal inside the currently observed map and reachable local costmap.
The navigation package publishes paths only; it does not move the vehicle.

## Pure algorithm tests

```bash
PYTHONPATH=src/nidar_navigation python3 -m pytest \
  src/nidar_navigation/test/test_planning_core.py -q
```

## Remaining limitations

1. The local costmap does not compensate for motion during an individual scan.
2. It does not classify obstacle height or distinguish ground clutter from
   flight-path obstacles in 3D.
3. The avoidance node emits recommendations only; it does not control velocity.
4. The local planner is bounded by the rolling costmap dimensions.
5. The validator is not a complete aircraft failsafe or certified collision
   avoidance system.
6. Dynamic-obstacle velocity estimation and predictive tracking are not
   implemented.
7. GCS overlays are telemetry visualization, not a safety interface.
8. ROS runtime, TF, colcon and end-to-end simulator tests must be run on the
   target ROS 2 installation; they were not available in the source audit
   environment.
