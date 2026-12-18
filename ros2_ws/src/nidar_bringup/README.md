# NIDAR Bringup

`ros2 launch nidar_bringup nidar_bringup.launch.py` starts the software stack.

By default it uses the virtual X2 LiDAR/odometry simulator. To use external
sensor topics instead, set `use_virtual_sensors:=false`; the external system
must publish `/scan`, `/odom`, and the required TF tree.

Optional camera switches:

- `enable_phone_camera:=true` requires `NIDAR_CAMERA_URL`.
- `enable_person_detection:=true` requires `ultralytics` and the installed YOLO11n weights.

This launch file does **not** start a flight controller and does not command
motors, arming, takeoff, landing, or physical movement. Navigation and mission
nodes publish goals and software status only.
