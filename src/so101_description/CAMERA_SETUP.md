# SO101 Camera Setup (Pick-and-Place Quiz)

**Author:** Vahid Behtaji · vahidbehtaji2013@gmail.com

Professional add-on for the vendor SO101 URDF: **no edits inside `SO-ARM100/`** — cameras live in `so101_description`.

## Design choice

| Mode | Parent frame | Use case |
|------|----------------|----------|
| `overhead` (default) | `world` | Workspace overview, YOLO + fixed view (quiz bonus) |
| `eye_in_hand` | `gripper_center_link` → `camera_holder_link` | Yellow holder + camera in opening (moves with gripper) |
| `both` | world + gripper | Multi-view perception |
| `none` | — | Robot only (MoveIt setup step) |

Aligns with SO-ARM100 optional mounts:
- [Overhead camera](https://github.com/TheRobotStudio/SO-ARM100/tree/main/Optional/Overhead_Cam_Mount_32x32_UVC_Module)
- [Wrist camera](https://github.com/TheRobotStudio/SO-ARM100/tree/main/Optional/Wrist_Cam_Mount_32x32_UVC_Module)

## TF tree (key frames)

```
world
├── overhead_camera_link → overhead_camera_optical_frame   [if overhead|both]
├── pick_target_link
└── base_link (SO101)
    └── … → gripper_link
              ├── gripper_center_link          [jaw centre reference]
              │     └── camera_holder_link     [yellow holder]
              │           └── wrist_camera_link → wrist_camera_optical_frame
              ├── moving_jaw_so101_v1_link
              └── gripper_frame_link           [MoveIt EE]
```

**MoveIt rule (from quiz):** estimate pose in camera frame → `tf2` → **`base_link`** → `setPoseTarget()`.

Config reference: `config/tf_frames.yaml`, `config/cameras/*.yaml`.

## Build

```bash
cd ~/vahid/interview/st_engineering/quiz/robot_arm_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select so101_description
source install/setup.bash
```

## Run RViz

```bash
# Fixed overhead camera (recommended for bonus YOLO)
ros2 launch so101_description display.launch.py camera_mode:=overhead

# Eye-in-hand
ros2 launch so101_description display.launch.py camera_mode:=eye_in_hand

# Both
ros2 launch so101_description display.launch.py camera_mode:=both
```

In RViz: enable **TF**, set **Fixed Frame** = `world`, verify camera frames and `pick_target_link`.

## Tune mount poses

Edit `urdf/sensors/camera_mounts.xacro` (`overhead_xyz`, `overhead_rpy`) or mirror values in `config/cameras/*.yaml`.

Default overhead pose (above green pick target):

- Position: `0.25, 0.0, 0.22` m in `world`
- Orientation: pitch `1.5708` rad (looks straight down at gripper workspace)

## Next steps (pipeline)

1. **MoveIt Setup Assistant** on `so101_with_cameras` (EE: `gripper_frame_link`).
2. **Target pose**
   - Manual: `pick_target_link` pose → transform to `base_link`.
   - Bonus: perception node publishes object pose → `tf2` → `base_link` → MoveIt.
3. Plan + execute; check EE pose vs target.

## Perception → base_link (pseudo-code)

```python
# pose_stamped in overhead_camera_optical_frame
import tf2_geometry_msgs  # if needed
transform = tf_buffer.lookup_transform('base_link', pose_stamped.header.frame_id, time)
pose_in_base = tf2_geometry_msgs.do_transform_pose(pose_stamped, transform)
move_group.set_pose_target(pose_in_base, 'gripper_frame_link')
```
