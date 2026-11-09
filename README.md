# dice_detector

ROS 2 Jazzy packages that detect a **single six-sided die** (red body, white pips, on a
black surface) with the wrist-mounted RealSense D435 of a Seeed Studio reBot Arm B601-DM.
They publish the **face value** and the **pose in the robot base frame**, ready for a
pick-and-place node.

| Package | Type | Contents |
|---|---|---|
| `dice_detector_msgs` | ament_cmake | `DiceDetection.msg` |
| `dice_detector` | ament_python | detector node, offline tuning tool, launch file, config |

## How it works

1. Threshold red in HSV, take the largest convex red blob as the die.
2. Find white, round blobs inside the die: these are the pips. Keep only the largest ones.
   Those are on the top face, which faces the camera; pips on side faces look smaller and
   oval.
3. The value is the number of pips. The top-face centre is the pip centroid (every standard
   pip layout is point-symmetric).
4. Depth is the median of the aligned depth over the top face. If the die has too little
   valid depth, it falls back to the table depth around the die minus `die_size_m`.
5. Deproject the point with the camera intrinsics and transform it to `base_frame` with TF2.
   The URDF already contains the camera, so no extra calibration step is needed.
6. Yaw comes from the die's edge direction, wrapped to [-45°, 45°) because a die looks the
   same every 90°.

## Build

```bash
cd ~/ros2_ws/src
git clone -b ccr-c97dc8cc-kwgdzy https://github.com/hibaldur/dice_detector.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --packages-up-to dice_detector
source install/setup.bash
```

## Run

1. Start the arm with Seeed's bringup (it publishes `robot_state_publisher` / TF incl. the camera).
2. Start the camera **with depth aligned to color**:
   ```bash
   ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true enable_sync:=true
   ```
   (or let the detector launch it: `launch_camera:=true`).
3. Start the detector:
   ```bash
   ros2 launch dice_detector dice_detector.launch.py
   ```
4. Watch the results:
   ```bash
   ros2 topic echo /dice_detector/detection
   ros2 run rqt_image_view rqt_image_view /dice_detector/debug_image
   ```
   In RViz, add `/dice_detector/pose` (PoseStamped) and `/dice_detector/marker`.

**Before the first run, check the frame names.** Run `ros2 run tf2_tools view_frames` and
make sure `base_frame` in `config/dice_detector.yaml` matches the reBot's base link. The
TF tree must also connect to the camera's `camera_color_optical_frame`. If the realsense
node and the URDF both publish the camera frames under the same names, you may need to
launch the camera with `publish_tf:=false` or with a matching `camera_name`. Follow Seeed's
guide for this.

## Topics

| Topic | Type | Notes |
|---|---|---|
| `/dice_detector/detection` | `dice_detector_msgs/DiceDetection` | every frame |
| `/dice_detector/pose` | `geometry_msgs/PoseStamped` | die centre in base frame, only when localised |
| `/dice_detector/marker` | `visualization_msgs/Marker` | cube for RViz |
| `/dice_detector/debug_image` | `sensor_msgs/Image` | annotated image (only computed when subscribed) |
| `/dice_detector/debug_mask` | `sensor_msgs/Image` | red mask (R) + pip mask (G) for tuning |

### Using the result in a pick-and-place node

Use the detection only when `detected and stable and value > 0 and depth_source != DEPTH_NONE`.
- `pose`: the die **centre** (top face minus half `die_size_m`) with yaw about the base Z axis.
  This is the grasp target. Approach from above and rotate the gripper by `yaw`.
- `top_face_point`: the centre of the top face.
- `pose_camera`: the same point in the camera optical frame.

The pose uses the TF at the image timestamp. Keep the arm still in an "observe" pose while
detecting, looking roughly straight down. The die should be at least ~20 cm from the camera,
because the D435's minimum depth is about 0.2–0.3 m at 1280×720. Closer is fine thanks to
the table-depth fallback, but the result is less accurate.

## Tuning

Every `vision.*` parameter is re-read on each frame, so you can tune live:

```bash
ros2 param set /dice_detector vision.pip_v_min 170
ros2 param set /dice_detector vision.red_s_min 80
```

Watch `/dice_detector/debug_mask`. The die should be solid red there and the pips green.
Pips drawn grey in `debug_image` were rejected. Once the values work, copy them into the YAML.

You can also tune offline on saved frames:

```bash
ros2 run dice_detector detect_image frame1.png frame2.png --out /tmp/dice --set pip_v_min=170
```

Common adjustments:
- Glare on a glossy die is read as extra pips: raise `vision.min_pip_circularity` or `vision.pip_v_min`.
- Pips are missed: lower `vision.pip_v_min`, raise `vision.pip_s_max`.
- The die is not found or is broken up: lower `vision.red_s_min` / `vision.red_v_min`.
- Measure your die and set `die_size_m`.

## Tests

The vision core has no ROS dependency and is tested on synthetic images:

```bash
cd dice_detector && python3 -m pytest test
# or: colcon test --packages-select dice_detector
```
