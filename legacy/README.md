# Legacy / Superseded Files

These files are preserved for reference but are not part of the active runtime:

- `ros_to_gcs.py` — earlier direct ROS-to-WebSocket tracking forwarder. It is
  superseded by `nidar_gcs_bridge` plus `gcs/ros_bridge.js`.
- `gcs_ros_bridge.js.backup` — earlier backup of the Node.js telemetry relay.
- `person_detection_node_backup.py` — earlier backup of the vision node.

Do not start these files alongside the active bridge; doing so can create
duplicate or incompatible telemetry paths. The active files and launch
instructions are documented in the root README.
