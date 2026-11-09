# Detection result for a single six-sided die.
# Published on every processed frame; check `detected` (and preferably `stable`)
# before using the pose.

uint8 DEPTH_DIE=0             # depth measured on the die's top face
uint8 DEPTH_TABLE_FALLBACK=1  # die depth missing; estimated from table depth minus die size
uint8 DEPTH_NONE=2            # no usable depth; pose fields are invalid

std_msgs/Header header        # frame_id = base frame (e.g. base_link), stamp = image stamp

bool detected                 # a die was found in the image
uint8 value                   # top face value 1-6; 0 = die found but pips could not be read
bool stable                   # same non-zero value for `stable_frames` consecutive frames
float32 confidence            # 0.0 - 1.0, heuristic

geometry_msgs/Pose pose       # die CENTRE (top face minus half the die size along base Z),
                              # orientation = yaw about base Z. Use this as the grasp target.
geometry_msgs/Point top_face_point  # centre of the top face, in base frame
float32 yaw                   # [rad] die rotation about base Z, in [-pi/4, pi/4) (90 deg symmetric)
float32 size                  # [m] measured edge length (approximate)

geometry_msgs/PoseStamped pose_camera  # top-face centre in the camera optical frame
uint8 depth_source            # one of DEPTH_* above
