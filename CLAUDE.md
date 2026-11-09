# Project context (handover notes)

## Hardware / software
- ROS 2 Jazzy, MoveIt 2, OpenCV, realsense2_camera.
- Seeed Studio reBot Arm B601-DM (DM model), installed with Seeed's default scripts from
  https://github.com/Seeed-Projects/reBotArmController_ROS2 (packages `rebotarm_bringup`,
  `rebotarm_moveit_config`, ...). Started with:
  `ros2 launch rebotarm_bringup driver.launch.py` + `ros2 launch rebotarm_moveit_config hardware.launch.py`
- Wrist-mounted RealSense D435. The user's URDF includes the camera and its offset from the end link.
- MoveIt: group `arm` (base_link -> gripper_tcp), group `gripper` (joint `finger_left`),
  joints `joint1`..`joint6`, base frame `base_link`. Gripper: control_msgs/GripperCommand on
  `/rebotarm/gripper/command`, DM open = -5.0, closed = 0.0 (from Seeed's pick_place.yaml).

## The task
- Dice: red body, white pips, black background; one die at a time.
- `dice_detector_msgs` + `dice_detector`: detect the die, publish value + pose in base_link
  (`/dice_detector/detection`). OpenCV HSV + pip counting, aligned depth, TF2.
- `dice_pick_place`: forever loop. Startup: go to `default`, open gripper. Loop: wait for a
  stable detection, pick (top-down, aligned to die yaw), even -> `drop_even`, odd -> `drop_odd`,
  open gripper, return to `default`. A missed grasp just continues the loop.
  `SPEED = 0.30` at the top of `pick_place_node.py` (user wants it easy to change).
- User preferences: Python 3; don't change `dice_detector` when working on pick and place.

## Status (nothing has been run on the real robot yet)
- The vision core and the pick-place logic have unit tests (synthetic images / pure functions).
  The ROS nodes have NOT been run on the robot or tested against MoveIt.
- The three static positions in `dice_pick_place/config/pick_place.yaml` are placeholders, and
  `positions_configured: false` blocks motion. The user is collecting real joint values with
  `ros2 run dice_pick_place print_position`.
- Fixed: ROS refused pick_place.yaml when lists mixed ints and floats. The launch file now loads it
  through `logic.load_params_file`.
- Open issue: RViz (Seeed's MoveIt launch) can't open mesh files (meshes/collision, meshes/visual).
  Seeed's repo installs the meshes correctly, so suspect: Seeed workspace not sourced or stale build,
  missing `ros-jazzy-realsense2-description` (camera added to URDF), or `file://` paths in the
  user's URDF. Need the exact `Could not load resource [...]` line.
- Unverified on hardware: gripper effort, `grasp_z_offset_m`, `grasp_rpy` [0, 1.57, 0] for
  top-down, realsense topic names (`/camera/camera/...`), possible duplicate camera TF from the
  realsense node vs the URDF (may need `publish_tf:=false`).

## Workspace layout on the user's PC
Clone into `~/ros2_ws/src/dice_detector`, build with
`colcon build --symlink-install --packages-up-to dice_pick_place`, then source
`/opt/ros/jazzy`, then Seeed's workspace, then `~/ros2_ws/install/setup.bash`.
