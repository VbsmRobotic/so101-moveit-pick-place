# so101_description

SO101 robot description with optional simulated cameras for the ST Engineering pick-and-place quiz.

**Author:** Vahid Behtaji  
**Email:** vahidbehtaji2013@gmail.com

## Quick start

```bash
cd ~/vahid/interview/st_engineering/quiz/robot_arm_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select so101_description
source install/setup.bash
ros2 launch so101_description display.launch.py camera_mode:=overhead
```

## Camera modes

| `camera_mode` | Description |
|---------------|-------------|
| `overhead` | Fixed camera above workspace (centred on pick target) |
| `eye_in_hand` | Camera on `gripper_frame_link` |
| `both` | Overhead + wrist |
| `none` | Robot only |

See [CAMERA_SETUP.md](CAMERA_SETUP.md) for TF frames and tuning.

## Tune camera pose

Edit `urdf/sensors/camera_mounts.xacro` (`overhead_xyz`, `overhead_rpy`) and rebuild.

## MoveIt (step 2)

See **[MOVEIT_SETUP.md](MOVEIT_SETUP.md)**. Export merged URDF:

```bash
src/so101_description/scripts/export_merged_urdf.sh none
```
