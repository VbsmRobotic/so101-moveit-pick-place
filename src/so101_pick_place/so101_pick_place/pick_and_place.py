#!/usr/bin/env python3
"""TF-based pick-and-place: pick_target_link -> place_target_link via MoveIt move_action.

Author: Vahid Behtaji <vahidbehtaji2013@gmail.com>
"""

from __future__ import annotations

import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import Pose, Quaternion
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    Constraints,
    JointConstraint,
    MotionPlanRequest,
    MoveItErrorCodes,
    OrientationConstraint,
    PlanningOptions,
    PositionConstraint,
)
from shape_msgs.msg import SolidPrimitive
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from tf2_ros import Buffer, TransformListener


READY_JOINTS = {
    "elbow_flex": -0.4,
    "shoulder_lift": -0.3,
    "shoulder_pan": 0.0,
    "wrist_flex": 0.3,
    "wrist_roll": 0.0,
}


def joint_goal_constraints(joints: dict[str, float], tol: float = 0.02) -> Constraints:
    constraints = Constraints()
    for name, position in joints.items():
        jc = JointConstraint()
        jc.joint_name = name
        jc.position = float(position)
        jc.tolerance_above = tol
        jc.tolerance_below = tol
        jc.weight = 1.0
        constraints.joint_constraints.append(jc)
    return constraints


def pose_goal_constraints(
    pose: Pose,
    frame_id: str,
    link_name: str,
    *,
    stamp=None,
    position_tol: float = 0.02,
    position_only: bool = False,
    orientation_tol: float = 0.5,
) -> Constraints:
    """Build MoveIt goal constraints (matches moveit kinematic_constraints/utils)."""
    constraints = Constraints()

    pos = PositionConstraint()
    pos.header.frame_id = frame_id
    if stamp is not None:
        pos.header.stamp = stamp
    pos.link_name = link_name
    pos.target_point_offset.x = 0.0
    pos.target_point_offset.y = 0.0
    pos.target_point_offset.z = 0.0
    pos.weight = 1.0

    sphere = SolidPrimitive()
    sphere.type = SolidPrimitive.SPHERE
    sphere.dimensions = [float(position_tol)]

    region_pose = Pose()
    region_pose.position = pose.position
    region_pose.orientation.w = 1.0

    pos.constraint_region.primitives = [sphere]
    pos.constraint_region.primitive_poses = [region_pose]
    constraints.position_constraints.append(pos)

    if not position_only:
        ori = OrientationConstraint()
        ori.header.frame_id = frame_id
        if stamp is not None:
            ori.header.stamp = stamp
        ori.link_name = link_name
        ori.orientation = pose.orientation
        ori.absolute_x_axis_tolerance = orientation_tol
        ori.absolute_y_axis_tolerance = orientation_tol
        ori.absolute_z_axis_tolerance = orientation_tol
        ori.weight = 1.0
        constraints.orientation_constraints.append(ori)
    return constraints


class PickPlaceNode(Node):
    def __init__(self) -> None:
        super().__init__("so101_pick_place")
        self.declare_parameters(
            namespace="",
            parameters=[
                ("planning_group", "manipulator"),
                ("planning_frame", "base_link"),
                ("end_effector_link", "gripper_frame_link"),
                ("pick_frame", "pick_target_link"),
                ("place_frame", "place_target_link"),
                ("pre_grasp_offset_z", 0.12),
                ("grasp_offset_z", 0.02),
                ("retreat_offset_z", 0.12),
                ("pre_place_offset_z", 0.12),
                ("place_offset_z", 0.02),
                ("goal_orientation_x", 0.0),
                ("goal_orientation_y", 0.7071068),
                ("goal_orientation_z", 0.0),
                ("goal_orientation_w", 0.7071068),
                ("position_only_goal", False),
                ("use_target_frame_orientation", False),
                ("use_current_ee_orientation", True),
                ("orientation_tolerance", 0.5),
                ("position_tolerance", 0.02),
                ("move_to_ready", True),
                ("approach_z_min", 0.19),
                ("staged_motion", True),
                ("place_shoulder_pan_offset", 0.12),
                ("planning_pipeline", "pilz_industrial_motion_planner"),
                ("planning_planner", "PTP"),
                ("joint_planning_pipeline", "ompl"),
                ("velocity_scaling", 0.15),
                ("acceleration_scaling", 0.15),
                ("planning_time_s", 10.0),
                ("gripper_open", 0.0),
                ("gripper_closed", 1.2),
                ("gripper_action", "gripper_controller/follow_joint_trajectory"),
                ("startup_wait_s", 60.0),
                ("wait_after_execute_s", 1.0),
            ],
        )

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._move_client = ActionClient(self, MoveGroup, "move_action")
        self._gripper_client = ActionClient(self, FollowJointTrajectory, self.p("gripper_action"))

        print("[so101_pick_place] Node created.", flush=True)

    def p(self, name: str):
        return self.get_parameter(name).value

    def wait_for_servers(self) -> bool:
        print("[so101_pick_place] Waiting for move_action...", flush=True)
        if not self._move_client.wait_for_server(timeout_sec=self.p("startup_wait_s")):
            self.get_logger().error("move_action not available")
            return False
        print("[so101_pick_place] Waiting for gripper controller...", flush=True)
        if not self._gripper_client.wait_for_server(timeout_sec=self.p("startup_wait_s")):
            self.get_logger().error("gripper action not available")
            return False
        print("[so101_pick_place] Action servers ready.", flush=True)
        return True

    def lookup_pose(self, object_frame: str, z_offset: float) -> Pose | None:
        try:
            tf = self._tf_buffer.lookup_transform(
                self.p("planning_frame"), object_frame, rclpy.time.Time()
            )
        except Exception as exc:
            self.get_logger().error(f"TF {self.p('planning_frame')} <- {object_frame}: {exc}")
            return None

        pose = Pose()
        pose.position.x = tf.transform.translation.x
        pose.position.y = tf.transform.translation.y
        pose.position.z = tf.transform.translation.z + z_offset
        if self.p("use_target_frame_orientation"):
            pose.orientation = tf.transform.rotation
        elif self.p("use_current_ee_orientation"):
            try:
                ee_tf = self._tf_buffer.lookup_transform(
                    self.p("planning_frame"),
                    self.p("end_effector_link"),
                    rclpy.time.Time(),
                )
                pose.orientation = ee_tf.transform.rotation
            except Exception as exc:
                self.get_logger().warn(f"EE orientation fallback: {exc}")
                pose.orientation.w = 1.0
        else:
            pose.orientation = Quaternion(
                x=self.p("goal_orientation_x"),
                y=self.p("goal_orientation_y"),
                z=self.p("goal_orientation_z"),
                w=self.p("goal_orientation_w"),
            )
        return pose

    def get_ee_pose(self) -> Pose | None:
        try:
            tf = self._tf_buffer.lookup_transform(
                self.p("planning_frame"),
                self.p("end_effector_link"),
                rclpy.time.Time(),
            )
        except Exception as exc:
            self.get_logger().error(f"TF EE lookup failed: {exc}")
            return None
        pose = Pose()
        pose.position.x = tf.transform.translation.x
        pose.position.y = tf.transform.translation.y
        pose.position.z = tf.transform.translation.z
        pose.orientation = tf.transform.rotation
        return pose

    def plan_to_pose(self, target: Pose, label: str) -> bool:
        """Plan to a Cartesian goal (Pilz PTP), using staged waypoints if enabled."""
        if not self.p("staged_motion"):
            return self.plan_and_execute(target, label)

        z_safe = max(float(target.position.z), float(self.p("approach_z_min")))
        transit_z = z_safe + 0.08
        max_step_xy = 0.008
        max_step_z = 0.04
        step_idx = 0

        while True:
            ee = self.get_ee_pose()
            if ee is None:
                return False

            dx = target.position.x - ee.position.x
            dy = target.position.y - ee.position.y
            dz = target.position.z - ee.position.z
            dist_xy = (dx * dx + dy * dy) ** 0.5

            if dist_xy < 0.015 and abs(dz) < 0.015:
                return True

            step = Pose()
            step.orientation = target.orientation
            if self.p("use_current_ee_orientation"):
                step.orientation = ee.orientation

            if dist_xy > 0.015 and ee.position.z < transit_z - 0.01:
                step.position.x = ee.position.x
                step.position.y = ee.position.y
                step.position.z = min(ee.position.z + max_step_z, transit_z)
            elif ee.position.z > z_safe + 0.02 and dist_xy <= 0.015:
                step.position.x = ee.position.x
                step.position.y = ee.position.y
                step.position.z = max(ee.position.z - max_step_z, z_safe)
            elif dist_xy > 0.015:
                scale = min(1.0, max_step_xy / dist_xy)
                step.position.x = ee.position.x + scale * dx
                step.position.y = ee.position.y + scale * dy
                step.position.z = max(ee.position.z, z_safe)
            elif abs(dz) > 0.015:
                step.position.x = ee.position.x
                step.position.y = ee.position.y
                step.position.z = ee.position.z + min(max_step_z, dz)
            else:
                step.position.x = target.position.x
                step.position.y = target.position.y
                step.position.z = target.position.z

            ok = self.plan_and_execute(step, f"{label}-s{step_idx}")
            if not ok:
                ok = self.plan_and_execute(step, f"{label}-s{step_idx}-retry")
            if not ok:
                return False
            step_idx += 1
            if step_idx > 40:
                self.get_logger().error(f"Staged motion exceeded step limit ({label})")
                return False

    def plan_and_execute_constraints(
        self, constraints: Constraints, label: str, *, use_joint_pipeline: bool = False
    ) -> bool:
        goal = MoveGroup.Goal()
        goal.request = MotionPlanRequest()
        goal.request.group_name = self.p("planning_group")
        if use_joint_pipeline:
            goal.request.pipeline_id = self.p("joint_planning_pipeline")
            goal.request.planner_id = ""
        else:
            goal.request.pipeline_id = self.p("planning_pipeline")
            goal.request.planner_id = self.p("planning_planner")
        goal.request.num_planning_attempts = 10
        goal.request.allowed_planning_time = float(self.p("planning_time_s"))
        goal.request.max_velocity_scaling_factor = float(self.p("velocity_scaling"))
        goal.request.max_acceleration_scaling_factor = float(self.p("acceleration_scaling"))
        goal.request.goal_constraints = [constraints]

        goal.planning_options = PlanningOptions()
        goal.planning_options.plan_only = False
        goal.planning_options.look_around = False
        goal.planning_options.replan = True
        goal.planning_options.replan_delay = 1.0

        print(f"[so101_pick_place] Planning+executing: {label}", flush=True)
        send = self._move_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send, timeout_sec=self.p("planning_time_s") + 30.0)
        if not send.done():
            self.get_logger().error(f"Timeout waiting for move_action goal ({label})")
            return False

        goal_handle = send.result()
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().error(f"move_action rejected goal ({label})")
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(
            self, result_future, timeout_sec=self.p("planning_time_s") + 60.0
        )
        if not result_future.done():
            self.get_logger().error(f"Timeout waiting for move_action result ({label})")
            return False

        result = result_future.result().result
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            self.get_logger().error(
                f"move_action failed ({label}) error_code={result.error_code.val} "
                f"(SUCCESS={MoveItErrorCodes.SUCCESS})"
            )
            return False

        print(f"[so101_pick_place] Done: {label}", flush=True)
        time.sleep(self.p("wait_after_execute_s"))
        return True

    def plan_and_execute(self, pose: Pose, label: str) -> bool:
        stamp = self.get_clock().now().to_msg()
        constraints = pose_goal_constraints(
            pose,
            self.p("planning_frame"),
            self.p("end_effector_link"),
            stamp=stamp,
            position_tol=float(self.p("position_tolerance")),
            position_only=bool(self.p("position_only_goal")),
            orientation_tol=float(self.p("orientation_tolerance")),
        )
        q = pose.orientation
        print(
            f"[so101_pick_place] Goal {label}: pos=[{pose.position.x:.3f}, "
            f"{pose.position.y:.3f}, {pose.position.z:.3f}] "
            f"ori=[{q.x:.3f}, {q.y:.3f}, {q.z:.3f}, {q.w:.3f}] "
            f"position_only={self.p('position_only_goal')}",
            flush=True,
        )
        return self.plan_and_execute_constraints(constraints, label)

    def move_to_ready(self) -> bool:
        print("[so101_pick_place] Moving to 'ready' group state...", flush=True)
        return self.plan_and_execute_constraints(
            joint_goal_constraints(READY_JOINTS), "ready", use_joint_pipeline=True
        )

    def transit_to_place_side(self) -> bool:
        """Rotate base toward place target (joint space — avoids lateral IK failures)."""
        goals = dict(READY_JOINTS)
        goals["shoulder_pan"] = float(READY_JOINTS["shoulder_pan"]) + float(
            self.p("place_shoulder_pan_offset")
        )
        print(
            f"[so101_pick_place] Place transit shoulder_pan -> {goals['shoulder_pan']:.3f}",
            flush=True,
        )
        return self.plan_and_execute_constraints(
            joint_goal_constraints(goals), "place-transit", use_joint_pipeline=True
        )

    def set_gripper(self, position: float) -> bool:
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ["gripper"]
        pt = JointTrajectoryPoint()
        pt.positions = [float(position)]
        pt.time_from_start = rclpy.duration.Duration(seconds=1.0).to_msg()
        goal.trajectory.points = [pt]

        send = self._gripper_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send, timeout_sec=10.0)
        if not send.done():
            self.get_logger().error("Gripper send timeout")
            return False
        goal_handle = send.result()
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().error("Gripper goal rejected")
            return False
        result = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result, timeout_sec=10.0)
        print(f"[so101_pick_place] Gripper -> {position}", flush=True)
        return True

    def run_sequence(self) -> None:
        if not self.wait_for_servers():
            return

        for frame, label in [
            (self.p("pick_frame"), "PICK target"),
            (self.p("place_frame"), "PLACE target"),
        ]:
            pose = self.lookup_pose(frame, 0.0)
            if pose:
                print(
                    f"[so101_pick_place] {label} in {self.p('planning_frame')}: "
                    f"[{pose.position.x:.3f}, {pose.position.y:.3f}, {pose.position.z:.3f}]",
                    flush=True,
                )

        print("[so101_pick_place] === Sequence start ===", flush=True)
        if self.p("move_to_ready") and not self.move_to_ready():
            return
        self.set_gripper(self.p("gripper_open"))

        steps = [
            (self.p("pick_frame"), self.p("pre_grasp_offset_z"), "pre-grasp pick"),
            (self.p("pick_frame"), self.p("grasp_offset_z"), "grasp pick"),
        ]
        for frame, z_off, label in steps:
            pose = self.lookup_pose(frame, z_off)
            if pose is None or not self.plan_to_pose(pose, label):
                return

        self.set_gripper(self.p("gripper_closed"))
        time.sleep(0.5)

        steps = [
            (self.p("pick_frame"), self.p("retreat_offset_z"), "retreat pick"),
        ]
        for frame, z_off, label in steps:
            pose = self.lookup_pose(frame, z_off)
            if pose is None or not self.plan_to_pose(pose, label):
                return

        print("[so101_pick_place] Transit: ready before place...", flush=True)
        if not self.move_to_ready():
            return

        steps = [
            (self.p("place_frame"), self.p("pre_place_offset_z"), "pre-place"),
            (self.p("place_frame"), self.p("place_offset_z"), "place"),
        ]
        for frame, z_off, label in steps:
            pose = self.lookup_pose(frame, z_off)
            if pose is None or not self.plan_to_pose(pose, label):
                return

        self.set_gripper(self.p("gripper_open"))
        pose = self.lookup_pose(self.p("place_frame"), self.p("retreat_offset_z"))
        if pose is not None:
            self.plan_to_pose(pose, "retreat place")

        print("[so101_pick_place] === Sequence complete ===", flush=True)


def main(args=None) -> None:
    print("[so101_pick_place] Starting...", flush=True)
    rclpy.init(args=args)
    node = PickPlaceNode()
    try:
        # Allow TF and move_group to come up
        for _ in range(30):
            rclpy.spin_once(node, timeout_sec=0.5)
        node.run_sequence()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
