# NIDAR AirMouse — Navigation and Mission Software Notes

## Included in this revision

- LiDAR sector detection with invalid/max-range filtering and TF-aware sensor
  extrinsics relative to `base_link`.
- Rolling local `OccupancyGrid` with ray-traced free space, unknown cells,
  occupied endpoints and clearance inflation.
- Advisory obstacle avoidance recommendations; no motor output.
- A*, Dijkstra, Theta* and persistent D* Lite replanning.
- Deterministic adaptive planner selection, path metrics and path validation.
- Frame-aware navigation goals: map-frame mission goals are transformed into
  the local-costmap frame before planning.
- Independent path validator with fresh LiDAR, local-costmap and odometry
  checks.
- Mission manager with software pre-flight, reachable-frontier selection,
  first-pose entry/exit reference, pause/hold and return-goal planning.
- Survivor registry interface capped at six localized records. A record is
  accepted only when an external localizer supplies `localized: true` and
  map-transformable coordinates.
- GCS telemetry for map, pose, obstacle points, local costmap, planned path,
  safety, person tracks and localized survivor markers.
- Restricted localhost GCS command bridge for mission-planning commands.
- Combined ROS 2 bringup launch for the software prototype.

## Verified in the source audit environment

- Pure navigation and mission-core tests: 26 passed.
- Python source syntax parsing: passed.
- JavaScript syntax checks with Node.js: passed.
- ROS package XML parsing: passed.

These checks do not prove ROS runtime operation.

## Not verified

The audit environment does not contain ROS 2 / `rclpy`, `colcon`, or
`slam_toolbox`. Therefore the following remain unverified:

- `colcon build` and ROS package installation.
- ROS node startup and launch-file execution.
- TF tree correctness on the target hardware.
- Live SLAM, LiDAR, camera, YOLO, mission manager and GCS integration.
- Sensor timing and performance on the actual onboard computer.
- Physical drone movement, safety, return, landing or emergency stop.

## Runtime interfaces and assumptions

- `/scan` is a `sensor_msgs/LaserScan`; a valid TF from `base_link` to the
  scan frame is required. Missing LiDAR TF makes obstacle sectors unknown
  and skips local-costmap publication.
- `/odom` is `nav_msgs/Odometry`, normally in `odom` with child `base_link`.
- SLAM publishes `/map` and `map -> odom`.
- The local costmap is published on `/nidar/local_costmap` in the odometry
  frame; unknown and inflated cells are treated as blocked by the planner.
- Mission goals are published on `/nidar/goal` in the SLAM map frame. The
  navigation node transforms goals into the costmap frame.
- The mission manager records the first valid localized pose as the entry /
  exit reference. It plans goals only; it cannot physically move the drone.
- Person tracks arrive on `/nidar/tracking`. They are detections, not survivor
  map locations.
- A separate calibrated localizer must publish JSON on
  `/nidar/survivor_locations` with `localized: true`, a stable ID, `x`, `y`,
  `frame_id`, and optional confidence/method.
- GCS software commands are limited to pre-flight, search start, pause,
  resume, return-goal request, software hold/reset and session reset. No
  actuator command is forwarded.

## Software-only bringup

```bash
cd ~/NIDAR-AirMouse-Mission-2/ros2_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
ros2 launch nidar_bringup nidar_bringup.launch.py
```

The default launch uses the virtual LiDAR/odometry simulator. It does not
start a flight controller.

## GCS

```bash
cd ~/NIDAR-AirMouse-Mission-2/gcs
npm install
npm run bridge
```

In a second terminal, run `npm start` and open `http://localhost:8080`.

## Safety boundary

No flight controller, motor interface, arming, takeoff, landing or hardware
emergency-stop integration is implemented. The GCS software hold only pauses
mission planning. Do not arm or fly a real vehicle with this prototype.

## Rulebook comparison status

The official NIDAR 2026–27 rulebook was not included in the uploaded ZIP.
This document is a source-code implementation note, not a rulebook compliance
certificate. A rulebook-based comparison requires the official PDF.
