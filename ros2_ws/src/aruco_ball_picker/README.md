# aruco_ball_picker

ROS 2 (Python) package with two nodes:

| Node | Does | Publishes |
|------|------|-----------|
| `aruco_node` | Opens the camera, detects the ArUco marker, estimates its pose | `/camera/image_raw` (Image), `/aruco/pose` (PoseStamped, marker pose in camera frame) |
| `ball_node` | Finds the blue ball in the image and converts its position into the marker's frame | `/ball/position` (PointStamped, `frame_id: aruco_marker`, meters) |

Only one process can open a camera, so `aruco_node` owns it and shares frames with `ball_node` on `/camera/image_raw`.

## How the ball position is computed

The ball's pixel centroid defines a ray from the camera. That ray is intersected with the marker plane
(z = `ball_center_height` in marker coordinates), then transformed into the marker frame
(`p_marker = Rᵀ (p_cam − t)`). The camera does not need to be perfectly level, and lens distortion is corrected.

Marker frame: origin at the marker center, x to the right and y up as printed, z out of the marker face toward the camera.
The ball is a sphere, so set `ball_center_height` to the ball radius (meters) if you want the sphere center; leave at 0.0 for its ground projection.
For a camera looking straight down the difference is small near the image center, but grows toward the image edges.

## Setup

1. Copy your calibration files into `config/` **before building**:
   `cam_matrix.p`, `dist_matrix.p` (the same ones your original script loads; recalibrate if you changed cameras/resolution — they must match the 1280x960 capture size).
2. Set `marker_side_length` in `config/params.yaml` (default 0.061 m).
3. Build and run:

```bash
cd ~/ros2_ws/src && cp -r /path/to/aruco_ball_picker .
cd ~/ros2_ws && colcon build --packages-select aruco_ball_picker
source install/setup.bash
ros2 launch aruco_ball_picker vision.launch.py
ros2 topic echo /ball/position
```

Debug windows: `ros2 launch ... ` then set `show_image: true` in `params.yaml` (needs a display), or run a node alone:
`ros2 run aruco_ball_picker ball_node --ros-args -p show_image:=true`.

## Tuning

- Blue thresholds: `hsv_lower` / `hsv_upper`; `min_area` rejects small blobs. Largest blob wins.
- `rate_hz` (default 10) limits camera processing; raw 1280x960 images are large, so keep it modest on a Pi.
- `marker_id`: -1 uses any visible marker; set an id if several markers are in view.
- If the marker is not seen for longer than `max_pose_age`, ball positions are not published (to avoid using a stale frame).

## Tests

`python3 -m pytest test/` checks the pixel-to-marker math against synthetically projected points (no camera needed).
