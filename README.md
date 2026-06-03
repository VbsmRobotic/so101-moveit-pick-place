# SO-101 MoveIt Pick-and-Place

ROS 2 Humble workspace for collision-free pick-and-place on the LeRobot SO-101 arm using MoveIt 2, TF-defined targets, and RViz2 visualization.

## Repository structure

```
so101-moveit-pick-place/
├── README.md
├── .gitignore
├── scripts/
└── src/
    ├── so101_description/   # URDF, meshes, cameras, targets
    ├── so101_moveit_config/
    └── so101_pick_place/
```

## Build

```bash
sudo apt install -y ros-humble-moveit ros-humble-moveit-setup-assistant \
  ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-xacro \
  ros-humble-robot-state-publisher ros-humble-joint-state-publisher-gui

source /opt/ros/humble/setup.bash
cd so101-moveit-pick-place
colcon build --symlink-install
source install/setup.bash
export ROS_PYTHON_EXECUTABLE=/usr/bin/python3
```

## Subscribers

| Topic | Type | Node |
|-------|------|------|
| `/joint_states` | `sensor_msgs/JointState` | `robot_state_publisher` |
| `/tf` | `tf2_msgs/TFMessage` | `so101_pick_place` |
| `/tf_static` | `tf2_msgs/TFMessage` | `so101_pick_place` |

## Publishers

| Topic | Type | Node |
|-------|------|------|
| `/joint_states` | `sensor_msgs/JointState` | `joint_state_broadcaster` |
| `/tf` | `tf2_msgs/TFMessage` | `robot_state_publisher` |
| `/tf_static` | `tf2_msgs/TFMessage` | `robot_state_publisher` |

## Launch

**Terminal 1 — MoveIt demo (RViz2 + move_group):**

```bash
ros2 launch so101_moveit_config demo.launch.py
```

**Terminal 2 — automated pick-and-place (after move_group is ready, ~30 s):**

```bash
ros2 run so101_pick_place pick_and_place --ros-args \
  --params-file install/so101_pick_place/share/so101_pick_place/config/pick_place.yaml
```

**Optional — URDF / cameras only:**

```bash
ros2 launch so101_description display.launch.py camera_mode:=eye_in_hand
```

## Author

Vahid Behtaji
