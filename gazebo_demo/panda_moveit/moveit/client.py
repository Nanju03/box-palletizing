"""Synchronous MoveIt 2 client backed by the Gazebo Panda arm controller."""

import math
import time

from geometry_msgs.msg import Pose, PoseStamped, Quaternion
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import CollisionObject, Constraints, JointConstraint, MoveItErrorCodes, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetPositionIK
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive


ARM_GROUP = "panda_arm"
ARM_JOINTS = tuple(f"panda_joint{i}" for i in range(1, 8))
READY = (0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785)
BASE_FRAME = "panda_link0"
FLANGE = "panda_link8"


class MotionError(RuntimeError):
    """MoveIt could not plan, validate, or execute the requested motion."""


class MoveItClient:
    def __init__(self, node, speed=0.65):
        if not 0 < speed <= 1:
            raise ValueError("MoveIt speed must lie in (0, 1]")
        self.node = node
        self.speed = speed
        self.joint_state = None
        self.motions = []
        self.state_sub = node.create_subscription(JointState, "/joint_states", self.on_joints,
                                                  qos_profile_sensor_data)
        self.move_action = ActionClient(node, MoveGroup, "/move_action")
        self.execute_action = ActionClient(node, ExecuteTrajectory, "/execute_trajectory")
        self.ik_srv = node.create_client(GetPositionIK, "/compute_ik")
        self.cartesian_srv = node.create_client(GetCartesianPath, "/compute_cartesian_path")
        self.scene_srv = node.create_client(ApplyPlanningScene, "/apply_planning_scene")

    def on_joints(self, message):
        if set(ARM_JOINTS).issubset(message.name):
            self.joint_state = message

    def wait_for_services(self, timeout=45.0):
        deadline = time.monotonic() + timeout
        for client in (self.move_action, self.execute_action):
            if not client.wait_for_server(timeout_sec=max(0.0, deadline - time.monotonic())):
                raise MotionError("MoveIt action server did not start")
        for client in (self.ik_srv, self.cartesian_srv, self.scene_srv):
            if not client.wait_for_service(timeout_sec=max(0.0, deadline - time.monotonic())):
                raise MotionError(f"MoveIt service did not start: {client.srv_name}")
        while self.joint_state is None and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        if self.joint_state is None:
            raise MotionError("Panda /joint_states did not arrive from Gazebo")

    def result(self, future, timeout, description):
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        if not future.done():
            future.cancel()
            raise MotionError(f"{description} timed out")
        return future.result()

    def action(self, client, goal, name, timeout=60.0):
        handle = self.result(client.send_goal_async(goal), 10.0, name + " acceptance")
        if not handle.accepted:
            raise MotionError(f"{name} goal was rejected")
        try:
            reply = self.result(handle.get_result_async(), timeout, name)
        except MotionError:
            self.result(handle.cancel_goal_async(), 5.0, name + " cancel")
            raise
        response = reply.result
        if response.error_code.val != MoveItErrorCodes.SUCCESS:
            raise MotionError(f"{name} failed (MoveIt code {response.error_code.val})")
        return response

    def joint_positions(self):
        if self.joint_state is None:
            raise MotionError("Panda /joint_states unavailable")
        positions = dict(zip(self.joint_state.name, self.joint_state.position))
        return tuple(positions[name] for name in ARM_JOINTS)

    def record(self, kind, trajectory):
        points = trajectory.joint_trajectory.points
        duration = points[-1].time_from_start if points else None
        self.motions.append({
            "kind": kind,
            "controller": "/panda_arm_controller/follow_joint_trajectory",
            "trajectory_points": len(points),
            "trajectory_seconds": duration.sec + duration.nanosec / 1e9 if duration else 0.0,
        })

    def move_joints(self, positions):
        if len(positions) != len(ARM_JOINTS) or not all(map(math.isfinite, positions)):
            raise ValueError("a Panda joint target needs seven finite positions")
        goal = MoveGroup.Goal()
        goal.request.group_name = ARM_GROUP
        goal.request.pipeline_id = "ompl"
        goal.request.planner_id = "RRTConnect"
        goal.request.num_planning_attempts = 2
        goal.request.allowed_planning_time = 3.0
        goal.request.max_velocity_scaling_factor = self.speed
        goal.request.max_acceleration_scaling_factor = self.speed
        goal.request.start_state.is_diff = True
        goal.request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=float(value), tolerance_above=0.002,
                            tolerance_below=0.002, weight=1.0)
            for name, value in zip(ARM_JOINTS, positions)
        ])]
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        response = self.action(self.move_action, goal, "MoveIt plan-and-execute")
        self.record("ompl", response.planned_trajectory)
        return response

    def ik_seeds(self, pose):
        yield self.joint_positions()
        azimuth = math.atan2(pose.position.y, pose.position.x)
        azimuth = max(-2.75, min(2.75, azimuth))
        yield (azimuth, *READY[1:])
        yield (azimuth, -0.45, 0.3, -2.05, 0.0, 2.25, 0.75)
        yield (azimuth, 0.2, -0.3, -1.8, 0.3, 2.2, -0.75)
        yield READY

    def ik_candidates(self, pose, frame_id=BASE_FRAME, *, avoid_collisions=True, link_name=FLANGE):
        candidates = []
        state = self.joint_state
        if state is None:
            raise MotionError("Panda /joint_states unavailable")
        for seed in self.ik_seeds(pose):
            request = GetPositionIK.Request()
            ik = request.ik_request
            ik.group_name = ARM_GROUP
            ik.ik_link_name = link_name
            ik.pose_stamped = PoseStamped(pose=pose)
            ik.pose_stamped.header.frame_id = frame_id
            ik.avoid_collisions = avoid_collisions
            ik.timeout.nanosec = 180_000_000
            ik.robot_state.is_diff = True
            positions = dict(zip(state.name, state.position))
            positions.update(zip(ARM_JOINTS, seed))
            ik.robot_state.joint_state.name = list(positions)
            ik.robot_state.joint_state.position = list(positions.values())
            response = self.result(self.ik_srv.call_async(request), 5.0, "MoveIt IK")
            if response.error_code.val != MoveItErrorCodes.SUCCESS:
                continue
            joints = response.solution.joint_state
            solution = dict(zip(joints.name, joints.position))
            candidate = tuple(solution[name] for name in ARM_JOINTS)
            if all(max(abs(a - b) for a, b in zip(candidate, previous)) > 0.025
                   for previous in candidates):
                candidates.append(candidate)
                yield candidate

    def move_pose(self, pose, frame_id=BASE_FRAME, *, avoid_collisions=True, link_name=FLANGE):
        error = None
        for candidate in self.ik_candidates(pose, frame_id, avoid_collisions=avoid_collisions,
                                            link_name=link_name):
            try:
                return self.move_joints(candidate)
            except MotionError as exc:
                error = exc
        xyz = pose.position
        description = f"{link_name} target ({xyz.x:.3f}, {xyz.y:.3f}, {xyz.z:.3f}) in {frame_id}"
        if error is not None:
            raise MotionError(f"{description}: {error}") from error
        raise MotionError(f"{description}: no valid inverse kinematics solution")

    def cartesian_move(self, poses, frame_id=BASE_FRAME, *, avoid_collisions=True, link_name=FLANGE):
        request = GetCartesianPath.Request()
        request.header.frame_id = frame_id
        request.start_state.is_diff = True
        request.group_name = ARM_GROUP
        request.link_name = link_name
        request.waypoints = list(poses)
        request.max_step = 0.008
        request.revolute_jump_threshold = 0.30
        request.avoid_collisions = avoid_collisions
        request.max_velocity_scaling_factor = self.speed
        request.max_acceleration_scaling_factor = self.speed
        response = self.result(self.cartesian_srv.call_async(request), 10.0, "MoveIt Cartesian planning")
        if response.error_code.val != MoveItErrorCodes.SUCCESS or response.fraction < 0.999:
            raise MotionError(f"MoveIt Cartesian path is incomplete ({response.fraction:.1%}, "
                              f"code {response.error_code.val})")
        if not response.solution.joint_trajectory.points:
            raise MotionError("MoveIt Cartesian path returned an empty trajectory")
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = response.solution
        result = self.action(self.execute_action, goal, "MoveIt Cartesian execution")
        self.record("cartesian", response.solution)
        return result

    def apply_scene(self, scene):
        request = ApplyPlanningScene.Request(scene=scene)
        response = self.result(self.scene_srv.call_async(request), 10.0, "MoveIt planning scene")
        if not response.success:
            raise MotionError("MoveIt rejected the planning scene update")

    def apply_boxes(self, boxes, frame_id=BASE_FRAME):
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        for name, pose, dimensions in boxes:
            obj = CollisionObject(id=name, pose=pose, operation=CollisionObject.ADD)
            obj.header.frame_id = frame_id
            obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(dimensions))]
            obj.primitive_poses = [Pose(orientation=Quaternion(w=1.0))]
            scene.world.collision_objects.append(obj)
        self.apply_scene(scene)
