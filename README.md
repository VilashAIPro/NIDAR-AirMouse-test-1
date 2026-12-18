# NIDAR AirMouse — Mission 2 Software Prototype

GPS-denied indoor mapping, person detection, frontier-goal planning and
Ground Control Station software for the NIDAR AirMouse project.

> **Safety status:** This repository is a non-actuating software prototype.
> It does not contain a verified flight controller, motor interface, arming,
> takeoff, landing, or physical emergency-stop integration. Mission nodes
> publish software goals and status only. Do not arm or fly a real vehicle
> using this code.

## Implemented modules

- **ROS 2 Jazzy workspace** for Ubuntu 24.04.
- **LiDAR integration:** YDLidar ROS 2 driver source and a virtual X2 simulator.
- **Mapping:** `slam_toolbox` launch and mapping parameters.
- **Vision:** phone RGB camera input and YOLO11 + ByteTrack person tracking.
- **Obstacle processing:** scan-sector classification, TF-aware sensor extrinsics,
  rolling local costmap and obstacle inflation.
- **Navigation planning:** A*, Dijkstra, Theta*, persistent D* Lite replanning,
  path metrics and an independent path-safety validator.
- **Mission orchestration:** software pre-flight, reachable-frontier goal
  selection, survivor-location registry (maximum six), pause/hold and
  return-to-recorded-entry/exit goal planning.
- **Ground Control Station:** ROS 2 map/pose/path/safety/detection telemetry,
  survivor status and a restricted software-command bridge.

## Important sensor limitations

- The phone camera is **RGB only**. It does not provide depth.
- YOLO11 + ByteTrack reports person detections/tracks. It does not calculate
  survivor coordinates on the arena map.
- The mission manager accepts independently computed survivor positions on
  `/nidar/survivor_locations`, but this repository does not yet include the
  depth/stereo/3D localizer that would produce those positions.
- Downward optical-flow hardware is not connected.
- Thermal/IR hardware is not installed. The GCS marks this sensor unavailable.

## Build the ROS 2 workspace

The bundled `ydlidar_ros2_driver` C++ package requires the bundled YDLidar SDK
to be installed first. The generated SDK build directory is intentionally not
included in the release ZIP.

```bash
cd ~/NIDAR-AirMouse-Mission-2/ros2_ws/src/YDLidar-SDK
cmake -S . -B build \\
  -DCMAKE_INSTALL_PREFIX="$HOME/.local" \\
  -DBUILD_EXAMPLES=OFF -DBUILD_TEST=OFF
cmake --build build --parallel
cmake --install build
export CMAKE_PREFIX_PATH="$HOME/.local:${CMAKE_PREFIX_PATH}"

cd ~/NIDAR-AirMouse-Mission-2/ros2_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

If you only need the virtual-sensor software prototype and do not need the
physical YDLidar driver, you can build the NIDAR packages without that vendor
driver package. The full workspace build above includes it.

If YOLO person detection is required, install a version of `ultralytics`
compatible with the ROS 2 Python environment. The model weights are installed
to the `nidar_vision` package share directory; `NIDAR_YOLO_MODEL` can override
the model path.

## Start the software stack

```bash
ros2 launch nidar_bringup nidar_bringup.launch.py
```

By default, this starts the virtual LiDAR/odometry simulator, SLAM, obstacle
navigation, mission manager and ROS/GCS bridge.

Optional launch arguments:

```bash
ros2 launch nidar_bringup nidar_bringup.launch.py use_virtual_sensors:=false
ros2 launch nidar_bringup nidar_bringup.launch.py enable_phone_camera:=true
ros2 launch nidar_bringup nidar_bringup.launch.py enable_person_detection:=true
```

For the phone camera, export `NIDAR_CAMERA_URL` before launching. When
`use_virtual_sensors:=false`, an external sensor/localization system must
publish `/scan`, `/odom`, `odom -> base_link`, `map -> odom`, and the TF from
`base_link` to the actual LiDAR frame.

## Start the Ground Control Station

Terminal 1:

```bash
cd ~/NIDAR-AirMouse-Mission-2/gcs
npm install
npm run bridge
```

Terminal 2:

```bash
cd ~/NIDAR-AirMouse-Mission-2/gcs
npm start
```

Open `http://localhost:8080`. The local WebSocket bridge listens on
`127.0.0.1:8765`; ROS telemetry and command datagrams use localhost UDP ports
`8766` and `8767`.

The GCS can request software planning actions such as pre-flight, start search,
pause, resume and return-to-entry/exit planning. Flight mode, landing and
motor-stop commands are not implemented. The software emergency hold pauses
mission planning only; it is not a physical emergency stop.

## Survivor localization interface

A separate calibrated depth/stereo/3D localization component must publish
localized positions as a `std_msgs/msg/String` JSON message on
`/nidar/survivor_locations`. The manager accepts only records with
`localized: true`, a stable `id`, `x`, `y`, and `frame_id`; it transforms the
position into the SLAM map frame and rejects points outside the map or in
known occupied cells. Up to six unique localized records are retained.

Example message shape (illustrative coordinates only):

```json
{
  "survivors": [
    {
      "id": "S1",
      "localized": true,
      "x": 1.2,
      "y": 2.3,
      "frame_id": "map",
      "confidence": 0.92,
      "method": "calibrated_depth_localizer"
    }
  ]
}
```

A YOLO bounding box alone must never be sent as a map coordinate.

## Tests

Pure algorithm tests can run without ROS 2:

```bash
PYTHONPATH=ros2_ws/src/nidar_navigation:ros2_ws/src/nidar_mission \
  python3 -m pytest \
  ros2_ws/src/nidar_navigation/test/test_planning_core.py \
  ros2_ws/src/nidar_mission/test/test_mission_core.py
```

ROS launch, TF connectivity, `colcon` build, hardware drivers, camera
streaming and end-to-end mission behavior must still be tested in the target
Ubuntu 24.04 / ROS 2 Jazzy environment.

## Rulebook compliance

The official NIDAR 2026–27 rulebook was not included in the uploaded project
archive. This README and the code audit therefore describe the current
software; they do not certify event-rule compliance. Compare the finished
system against the actual rulebook before submission.

## Repository structure

- `gcs/` — browser GCS and local WebSocket/UDP bridge
- `maps/` — indoor map assets
- `ros2_ws/src/nidar_lidar/` — LiDAR simulator
- `ros2_ws/src/nidar_mapping/` — SLAM launch and configuration
- `ros2_ws/src/nidar_navigation/` — obstacle processing and path planning
- `ros2_ws/src/nidar_mission/` — mission state and frontier-goal orchestration
- `ros2_ws/src/nidar_vision/` — phone RGB camera and person detection
- `ros2_ws/src/nidar_gcs_bridge/` — ROS/GCS telemetry and command bridge
- `ros2_ws/src/nidar_bringup/` — combined software launch
- `ros2_ws/src/nidar_flight/` — intentionally unimplemented flight interface
- `ros2_ws/src/ydlidar_ros2_driver/` and `YDLidar-SDK/` — vendor driver sources



## GCS UI integration update

The `gcs/` frontend assets (`index.html`, `styles.css`, `app.js`, `map.js`,
`cameras.js`, and `server.js`) have been replaced with the supplied
`nidar-airmouse-gcs` repository UI, while retaining the NIDAR ROS/WebSocket
bridge and its `ws` dependency. The new UI is connected to the existing
software telemetry protocol only; no physical flight-controller interface
has been added. See `gcs/README.md` for startup instructions and safety limits.
