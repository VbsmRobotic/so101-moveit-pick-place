#!/usr/bin/env bash
# Author: Vahid Behtaji <vahidbehtaji2013@gmail.com>
# Print SRDF-ready lines for the five manipulator joints (radians).
# Run while the arm is held in the pose you want to save (e.g. after Plan in RViz).
set -euo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source install/setup.bash 2>/dev/null || true
export ROS_PYTHON_EXECUTABLE="${ROS_PYTHON_EXECUTABLE:-/usr/bin/python3}"

python3 <<'PY'
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

ARM = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]

rclpy.init()
node = Node("print_manipulator_joints")
msg = None

def cb(m: JointState) -> None:
    global msg
    msg = m

node.create_subscription(JointState, "/joint_states", cb, 10)
for _ in range(50):
    rclpy.spin_once(node, timeout_sec=0.1)
    if msg is not None:
        break

if msg is None:
    raise SystemExit("ERROR: No /joint_states. Is demo.launch.py running?")

for j in ARM:
    if j not in msg.name:
        print(f'  <joint name="{j}" value="???"/>  <!-- missing -->')
        continue
    val = msg.position[msg.name.index(j)]
    print(f'  <joint name="{j}" value="{val:.6f}"/>')

node.destroy_node()
rclpy.shutdown()
PY
