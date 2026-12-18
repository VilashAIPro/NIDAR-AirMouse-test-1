# NIDAR AirMouse — Source Audit and Rebuild Report

## Input reviewed

- Uploaded archive: `NIDAR_AirMouse_Full_Project_20261218_080916.zip`
- Original archive: 685 files (825 ZIP entries), approximately 19 MB.
- Archive integrity: ZIP CRC test passed.
- The official NIDAR 2026–27 rulebook was **not** present. Four YDLidar SDK PDFs were present, but none was the event rulebook.

## Main changes made

1. Added `nidar_mission`:
   - Software pre-flight state.
   - Captures the first fresh pose transformed into the SLAM map frame as the entry/exit reference.
   - Selects reachable free frontier cells adjacent to unknown map cells.
   - Requests a return goal when no reachable frontier remains or six localized survivor records have been received.
   - Supports pause, resume, software hold and session reset.
   - Publishes `/nidar/goal`, `/nidar/mission/status` and `/nidar/survivors`.
2. Added `nidar_bringup` launch to start the virtual sensor simulator, SLAM, navigation, mission manager and ROS/GCS bridge.
3. Added `nidar_flight` documentation clarifying that no flight-controller or actuator implementation exists.
4. Corrected LiDAR sensor-frame handling:
   - Applies the `base_link` ↔ LiDAR TF translation and yaw to obstacle sectors and local-costmap rays.
   - Missing LiDAR TF fails closed: obstacle sectors become unknown and local-costmap publication is skipped.
5. Added map/costmap frame transformations for mission goals.
6. Retained the D* Lite planner instance across map updates; the ROS planner now tries its preferred planner first and only falls back if it cannot produce a validated path.
7. Expanded the rolling local costmap to 16 m × 16 m.
8. Added an explicit invalid-path publication when planner transforms are unavailable.
9. Connected GCS software-planning commands through the localhost WebSocket/UDP/ROS path.
10. Connected vision tracks to the GCS as detections pending localization. The GCS only displays a map marker for a record supplied by the independent survivor-localization interface.
11. Corrected GCS sensor and control claims:
    - Phone camera is labelled RGB, not RGB-D.
    - Downward optical-flow and thermal/IR views are explicitly marked unavailable.
    - Landing, flight-mode and motor-stop controls are disabled/not forwarded.
    - Emergency button is a software mission hold only; it does not stop motors.
12. Fixed YOLO model installation path and package runtime metadata.
13. Added module READMEs and refreshed the root README with build, launch, topic and limitation notes.

## Source cleanup

The following generated or accidental items were excluded from the clean release:

- ROS log output under `log/`.
- Generated `YDLidar-SDK/build/` CMake output (recreate/build the bundled SDK before compiling the physical `ydlidar_ros2_driver`; simulator-only builds can target `nidar_bringup`).
- Python bytecode and test caches.
- Empty/accidental root files `done`, `echo`, and `ros2`.
- The accidental `--short` text file.
- The blank `nidar_vision/setup.py.save`.

Potentially useful old code was preserved under `legacy/` rather than deleted:

- Previous root `ros_to_gcs.py`.
- Previous `gcs/ros_bridge.js.backup`.
- Previous `person_detection_node_backup.py`.

These are not part of the active runtime. Do not start them alongside the active bridge.

## Verification performed

- Pure navigation and mission-core tests: **26 passed**.
- Python AST syntax check: 67 Python files, no syntax errors.
- ROS `package.xml` parsing: 9 files, no XML errors.
- YAML parsing: 19 files, no parse errors.
- Node.js syntax checks: 5 JavaScript files, all passed.
- ROS Python package `setup.py --name` metadata checks: 8 packages passed.
- GCS static HTTP server smoke test: `/` returned HTTP 200.
- GCS path traversal check: `/../README.md` returned HTTP 403.
- Preliminary scan for common API-key/private-key patterns and secret-like filenames found no matches. This is not a guarantee that no credentials exist.

## Remaining gaps — do not treat as complete

1. **Rulebook compliance is not certified.** The official event rulebook was not included; an exact clause-by-clause comparison still requires that PDF.
2. **Survivor localization is not implemented.** YOLO/ByteTrack produces image-space person tracks only. A calibrated depth, stereo, 3D point-cloud or other validated localizer must publish map-frame positions to `/nidar/survivor_locations`.
3. **Physical autonomous flight is not implemented.** The mission manager publishes goals and state only. No controller converts paths into safe vehicle motion.
4. **No arming, takeoff, landing, motor control or hardware emergency stop is implemented.**
5. **The virtual sensor simulator follows a scripted trajectory.** It does not yet follow the planner's goals; therefore a successful software plan is not proof of autonomous navigation.
6. **No depth camera, downward optical-flow sensor or thermal/IR camera is included.**
7. **ROS runtime integration is not verified in this audit environment.** ROS 2, `rclpy`, `colcon` and `slam_toolbox` were unavailable. A `colcon build`, launch test, live TF/SLAM test and end-to-end simulator test must be run on the target Ubuntu 24.04 / ROS 2 Jazzy machine.
8. **GCS bridge runtime is not fully verified.** JavaScript syntax and the static HTTP server passed, but the Node `ws` dependency was not installed in this audit environment. Run `npm install` on the target machine before starting the WebSocket bridge.

## Safety statement

This deliverable is a software prototype for review and simulation. It is not flight-ready and must not be used to arm or fly a real aircraft.
