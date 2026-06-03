# SO101 pick-and-place (Method 3 — TF + MoveIt)

**Author:** Vahid Behtaji · vahidbehtaji2013@gmail.com

## IMPORTANT — before every launch

**1. Stop old processes** (required if a previous launch was interrupted):

```bash
bash ~/vahid/interview/st_engineering/quiz/robot_arm_ws/scripts/stop_moveit_demo.sh
```

**2. Use system Python for this node** (workspace `virtual_env_manager` can hang `ros2`):

```bash
export ROS_PYTHON_EXECUTABLE=/usr/bin/python3
```

## Run (recommended: two terminals)

**Terminal 1 — MoveIt demo:**

```bash
cd ~/vahid/interview/st_engineering/quiz/robot_arm_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_PYTHON_EXECUTABLE=/usr/bin/python3
ros2 launch so101_moveit_config demo.launch.py
```

Wait until you see: **`You can start planning now!`**

**Terminal 2 — pick & place (after ~30 s):**

```bash
cd ~/vahid/interview/st_engineering/quiz/robot_arm_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_PYTHON_EXECUTABLE=/usr/bin/python3
ros2 run so101_pick_place pick_and_place --ros-args \
  --params-file install/so101_pick_place/share/so101_pick_place/config/pick_place.yaml
```

You should see prints like:

```
[so101_pick_place] Starting...
[so101_pick_place] Node created.
[so101_pick_place] Waiting for move_action...
[so101_pick_place] === Sequence start ===
```

**Or one command** (after `colcon build`):

```bash
export ROS_PYTHON_EXECUTABLE=/usr/bin/python3
ros2 launch so101_pick_place pick_and_place.launch.py
```

Wait **~20 seconds** after RViz opens.

## Check controllers (must respond in &lt; 2 s)

```bash
export ROS_PYTHON_EXECUTABLE=/usr/bin/python3
ros2 control list_controllers
```

Expected **active**:

- `joint_state_broadcaster`
- `manipulator_controller`
- `gripper_controller`

If this command **hangs**, run `stop_moveit_demo.sh` and start again (only one demo).

## Frames

| Frame | Ball |
|-------|------|
| `pick_target_link` | Green — pick |
| `place_target_link` | Blue — place |

Targets are transformed to `base_link`; MoveIt plans for `gripper_frame_link`.

## Tune

`config/pick_place.yaml` — heights and gripper values.

`so101_description/urdf/so101_extras.urdf.xacro` — ball positions, then:

```bash
./src/so101_description/scripts/export_merged_urdf.sh eye_in_hand
colcon build --packages-select so101_description so101_moveit_config
```
