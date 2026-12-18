# NIDAR Mission Manager

The `mission_manager` node performs software mission orchestration only.

## Inputs

- `/map` — SLAM `nav_msgs/OccupancyGrid`.
- `/odom` — `nav_msgs/Odometry`.
- `/scan` — fresh LiDAR heartbeat.
- `map -> odom` TF — required to save the entry/exit reference and transform
  the robot pose.
- `/nidar/path_valid` — independent local-path validation.
- `/nidar/tracking` — visual tracks; these are counted as detections only.
- `/nidar/survivor_locations` — optional independent localization records.
- `/nidar/gcs_command` — restricted software mission commands.

## Outputs

- `/nidar/goal` — `geometry_msgs/PoseStamped` frontier or return goal in the
  SLAM map frame.
- `/nidar/mission/status` — JSON status, phase, reason, goal and safety-boundary
  metadata.
- `/nidar/survivors` — only independently localized survivor records.

## Mission behavior

1. Records the first fresh odometry pose transformed into the SLAM map frame
   as the entry/exit reference.
2. Software pre-flight requires a recent map, LiDAR and odometry stream.
3. Search selects a reachable free frontier adjacent to unknown map cells.
4. Up to six unique localized survivor records are retained.
5. When the localization limit is reached or no reachable frontier remains,
   a return-to-entry/exit goal is published.
6. Reaching the recorded entry/exit pose in the reported localization frame
   changes the software phase to `complete`.

## Survivor localization input

A separate calibrated depth/stereo/3D localizer must publish a JSON
`std_msgs/msg/String` message on `/nidar/survivor_locations`:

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

The `localized: true` field is required. A YOLO bounding box or a 2D RGB
person detection is not a map coordinate. This repository does not yet contain
the depth/geometry localizer.

## Safety boundary

The node publishes navigation goals and status only. It does not control
motors, arming, takeoff, landing or physical return. The software hold does not
stop a vehicle. A separately validated flight controller and physical E-stop
are required for real movement.
