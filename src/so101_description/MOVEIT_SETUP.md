# MoveIt Setup Assistant — SO101 (quiz)

**Author:** Vahid Behtaji · vahidbehtaji2013@gmail.com

Step 2 after TF verification: generate `so101_moveit_config` from the merged URDF.

## Prerequisites

```bash
sudo apt install -y \
  ros-humble-moveit \
  ros-humble-moveit-setup-assistant \
  ros-humble-moveit-planners-ompl \
  ros-humble-warehouse-ros-sqlite

cd ~/vahid/interview/st_engineering/quiz/robot_arm_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select so101_description
source install/setup.bash
```

## 1. Export merged URDF

Uses the same merge as `display.launch.py` (extras + vendor meshes).

```bash
cd src/so101_description/scripts
chmod +x export_merged_urdf.sh

# First pass (recommended): robot + world + pick_target, no camera links
./export_merged_urdf.sh none

# After planning works, re-run with eye-in-hand collision geometry
./export_merged_urdf.sh eye_in_hand
```

Output files:

| File | Use |
|------|-----|
| `urdf/export/so101_for_moveit_none.urdf` | **Start here** — MoveIt Setup Assistant |
| `urdf/export/so101_for_moveit_eye_in_hand.urdf` | Second pass — holder + camera in scene |

Verify:

```bash
check_urdf $(ros2 pkg prefix so101_description)/share/so101_description/urdf/export/so101_for_moveit_none.urdf
```

**Important:** Run Setup Assistant only after `source install/setup.bash` so `package://so101_description/meshes/...` resolves.

---

## 2. Start MoveIt Setup Assistant

```bash
source /opt/ros/humble/setup.bash
source ~/vahid/interview/st_engineering/quiz/robot_arm_ws/install/setup.bash
ros2 run moveit_setup_assistant moveit_setup_assistant
```

---

## 3. Start screen — load URDF

| Field | Value |
|-------|--------|
| **Load Files** → URDF | `robot_arm_ws/src/so101_description/urdf/export/so101_for_moveit_none.urdf` |
| **Package path** | `robot_arm_ws/src/so101_description` (folder containing `package.xml`) |

Click through until the 3D model appears. If meshes are missing, re-source the workspace and set package path again.

---

## 4. Self-Collisions

- Click **Generate Collision Matrix**
- Review pairs; disable obvious false positives (e.g. adjacent arm links) if needed
- **Never** disable collisions between arm and `camera_holder_link` when using `eye_in_hand` URDF

---

## 5. Virtual Joints

| Setting | Value |
|---------|--------|
| **Add Virtual Joint** | Yes |
| **Child link** | `base_link` |
| **Parent frame** | `world` |
| **Type** | `fixed` |

(URDF already has `world` → `base_link` via `world_base_joint`; this tells MoveIt the robot is fixed in the world.)

---

## 6. Planning Groups

### Group: `arm` (required)

| Setting | Value |
|---------|--------|
| **Kinematic Solver** | KDL or LMA |
| **Kin. Solver Search Resolution** | `0.005` |
| **Kin. Solver Timeout** | `0.05` s |

**Joints to add** (6 — do **not** include `gripper` here):

1. `shoulder_pan`
2. `shoulder_lift`
3. `elbow_flex`
4. `wrist_flex`
5. `wrist_roll`
6. `gripper` — optional: some configs put gripper in a separate group; for pick-and-place include it in `arm` **or** add group `gripper` with joint `gripper` only

**Recommended for quiz:** one group `manipulator` with all **6** revolute joints above.

### Group: `gripper` (optional)

| Joint | `gripper` only |

Use if you want open/close presets separate from arm IK.

---

## 7. Robot Poses

Add at least:

| Pose name | Purpose |
|-----------|---------|
| `home` | Safe neutral (all joints ≈ 0) |
| `ready` | Pre-grasp near workspace |
| `observe` | Eye-in-hand view toward `pick_target_link` (tune later) |

---

## 8. End Effectors

| Field | Value |
|-------|--------|
| **Name** | `gripper` |
| **Planning group** | `manipulator` (or `arm`) |
| **Parent link** | `gripper_frame_link` |
| **Parent group** | same as above |

**Do not** use `wrist_camera_link` or `camera_holder_link` as EE — quiz EE is `gripper_frame_link`.

---

## 9. Passive Joints

Leave empty (all arm joints are active).

---

## 10. ROS 2 Control (skip for RViz-only quiz)

For **RViz + MoveIt** without Gazebo:

- Skip **ROS 2 Control** and **Controllers** screens, **or**
- Click through with defaults (no hardware)

Add `ros2_control` later if you use Gazebo.

---

## 11. MoveIt Controllers (skip / defaults)

Skip or use defaults for visualization-only planning.

---

## 12. Perception (skip)

Skip for now; add perception in a later package.

---

## 13. Launch Files

- Enable **Generate Launch Files**
- **MoveIt Config Package Path:**  
  `robot_arm_ws/src/so101_moveit_config` (new package — create empty folder or let MSA create it)

Click **Generate Package**.

---

## 14. After generation

```bash
cd ~/vahid/interview/st_engineering/quiz/robot_arm_ws
colcon build
source install/setup.bash
ros2 launch so101_moveit_config demo.launch.py
```

(Exact launch file name depends on MSA output — often `demo.launch.py` or `move_group.launch.py`.)

---

## 15. Second pass — `eye_in_hand` URDF

When `none` planning works:

1. Re-open Setup Assistant → load existing `so101_moveit_config`
2. **Reload** robot description from `so101_for_moveit_eye_in_hand.urdf`
3. Regenerate collision matrix (holder + camera meshes)
4. Regenerate config

---

## Quick reference — frames & joints

```
Planning frame:     base_link
Virtual joint:      world → base_link (fixed)
End effector link:  gripper_frame_link
Actuated joints:    shoulder_pan, shoulder_lift, elbow_flex,
                    wrist_flex, wrist_roll, gripper
Fixed extras:       pick_target_link, camera_holder_link,
                    wrist_camera_link (eye_in_hand only)
```

## Step 3 preview (after MoveIt)

1. Set start state (`home`)
2. Target: transform `pick_target_link` → `base_link` via `tf2`
3. `move_group.set_pose_target(pose_in_base, end_effector_link="gripper_frame_link")`
4. Plan → execute → check EE pose vs target

See `CAMERA_SETUP.md` for perception → `base_link` chain.
