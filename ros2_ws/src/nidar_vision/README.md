# NIDAR Vision

## Current pipeline

- `phone_camera` reads an IP camera stream from `NIDAR_CAMERA_URL` and publishes
  RGB frames to `/nidar/camera/image_raw`.
- `person_detection` runs YOLO11n person detection and ByteTrack tracking.
- `/nidar/detections` and `/nidar/tracking` contain class, track/person IDs,
  confidence and image bounding boxes.
- `/nidar/camera/detection_image` contains the annotated RGB frame.

The YOLO model is installed under the package share directory at
`share/nidar_vision/models/yolo11n.pt`. Set `NIDAR_YOLO_MODEL` to override it.

## Important limitations

This is a monocular RGB camera pipeline. It does not provide depth, stereo,
range, camera-to-map calibration, or world-coordinate survivor localization.
A person bounding box is only a visual detection. It must not be treated as a
survivor's arena position.

The current repository does not include downward optical-flow or thermal/IR
camera hardware.
