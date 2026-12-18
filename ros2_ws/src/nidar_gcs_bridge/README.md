# NIDAR ROS 2 / GCS Bridge

The bridge forwards ROS 2 telemetry to the local GCS WebSocket relay:

- ROS → UDP `127.0.0.1:8766` → WebSocket `127.0.0.1:8765`.
- Browser software-planning requests → UDP `127.0.0.1:8767` → `/nidar/gcs_command`.

Only the following planning commands are forwarded:
`pre_flight`, `start_mission`, `pause`, `resume`, `return_to_exit`,
`emergency_stop`, `emergency_reset`, and `reset_session`.

The bridge does not forward flight-mode, arm, takeoff, land, motor or actuator
commands. All UDP sockets bind to localhost. A software emergency hold only
pauses mission planning; it is not a physical emergency stop.

Person tracks are displayed as detections pending localization. Map markers
are sent only from `/nidar/survivors`, which is populated by the mission
manager after an external localizer provides validated map-frame coordinates.
