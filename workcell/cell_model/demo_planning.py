"""Plan empty-arm motion with MoveIt/OMPL and check loaded Cartesian samples in its scene."""

import math
from dataclasses import dataclass
from itertools import pairwise, product

import numpy as np
import PyKDL as kdl
import rclpy
from build_cell import BOTTOM_SCAN, g2_face_offset, load_cell
from geometry_msgs.msg import Pose
from moveit_msgs.msg import (
    AttachedCollisionObject,
    CollisionObject,
    Constraints,
    JointConstraint,
    PlanningSceneComponents,
    RobotState,
)
from moveit_msgs.srv import (
    ApplyPlanningScene,
    GetMotionPlan,
    GetPlanningScene,
    GetStateValidity,
)
from shape_msgs.msg import SolidPrimitive

READY = {
    "nero": (0.0,) * 7,
    "panda": (-math.pi / 4, -math.pi / 4, 0, -3 * math.pi / 4, 0, math.pi / 2, math.pi / 4),
}
FINGERS = {"nero": "nero_g2_finger_1_joint", "panda": "panda_finger_joint1"}
OPEN = {"nero": 0.034, "panda": 0.040}
PARCEL_PREFIX = "demo_parcel_"


def arm_joints(arm):
    return [f"{arm}_joint{i}" for i in range(1, 8)]


def initial_joints():
    values = {name: value for arm, pose in READY.items() for name, value in zip(arm_joints(arm), pose)}
    values.update({name: OPEN[arm] for arm, name in FINGERS.items()})
    values["turntable_index_joint"] = 0.0
    values.update({f"inspection_slot_{i}_spin_joint": 0.0 for i in range(1, 4)})
    return values


def pose_msg(point, yaw=0.0, roll=0.0):
    msg = Pose()
    msg.position.x, msg.position.y, msg.position.z = map(float, point)
    q = kdl.Rotation.RPY(roll, 0, yaw).GetQuaternion()
    msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = q
    return msg


@dataclass(frozen=True)
class Parcel:
    name: str
    label: str
    size: tuple
    grasp_height: float
    jaw_width: float

    @property
    def collision_id(self):
        return PARCEL_PREFIX + self.name

    def shape(self, frame, point, yaw):
        obj = CollisionObject()
        obj.header.frame_id = frame
        obj.id = self.collision_id
        shape = SolidPrimitive()
        # Model contact at a supporting plane with 0.5 mm tolerance per face.
        if self.name.startswith("B"):
            shape.type = SolidPrimitive.BOX
            shape.dimensions = [v - 0.001 for v in self.size]
        else:
            shape.type = SolidPrimitive.CYLINDER
            shape.dimensions = [self.size[2] - 0.001, max(self.size[:2]) / 2 - 0.0005]
        obj.primitives = [shape]
        obj.primitive_poses = [pose_msg(point, yaw)]
        return obj


def robot_state(joints, attached=None):
    result = RobotState()
    result.joint_state.name = list(joints)
    result.joint_state.position = [float(v) for v in joints.values()]
    if attached is not None:
        result.attached_collision_objects = [attached]
    return result


def urdf_origin(joint):
    origin = joint.find("origin")
    if origin is None:
        return kdl.Frame()
    xyz = map(float, origin.get("xyz", "0 0 0").split())
    rpy = map(float, origin.get("rpy", "0 0 0").split())
    return kdl.Frame(kdl.Rotation.RPY(*rpy), kdl.Vector(*xyz))


def joint_array(values):
    result = kdl.JntArray(len(values))
    for i, value in enumerate(values):
        result[i] = value
    return result


class Arm:
    def __init__(self, name, model):
        self.name = name
        self.tip = name + "_grasp_tcp"
        base = "nero_base_link" if name == "nero" else "panda_link0"
        parents = {j.find("child").get("link"): j for j in model.findall("joint")}
        self.base = urdf_origin(parents[base])
        chain = kdl.Chain()
        walk = []
        link = self.tip
        while link != base:
            joint = parents[link]
            walk.append((link, joint))
            link = joint.find("parent").get("link")
        low, high = [], []
        for link, joint in reversed(walk):
            origin = urdf_origin(joint)
            if joint.get("type") == "revolute":
                axis = kdl.Vector(*map(float, joint.find("axis").get("xyz").split()))
                segment_joint = kdl.Joint(joint.get("name"), origin.p, origin.M * axis, kdl.Joint.RotAxis)
                limit = joint.find("limit")
                safety = joint.find("safety_controller")
                low.append(
                    float(limit.get("lower") if safety is None else safety.get("soft_lower_limit"))
                )
                high.append(
                    float(limit.get("upper") if safety is None else safety.get("soft_upper_limit"))
                )
            else:
                segment_joint = kdl.Joint(joint.get("name"), kdl.Joint.Fixed)
            chain.addSegment(kdl.Segment(link, segment_joint, origin))
        self.low, self.high = np.array(low), np.array(high)
        self.chain = chain  # The KDL solvers hold a reference to this chain.
        self.fk = kdl.ChainFkSolverPos_recursive(chain)
        self.ik = kdl.ChainIkSolverPos_LMA(chain, 1e-6, 110, 1e-13)

    def tcp_position(self, joints):
        frame = kdl.Frame()
        self.fk.JntToCart(joint_array(joints), frame)
        return np.array(list((self.base * frame).p))

    def solve(self, point, yaw, seed):
        goal = self.base.Inverse() * kdl.Frame(kdl.Rotation.RPY(math.pi, 0, yaw), kdl.Vector(*point))
        out = kdl.JntArray(7)
        self.ik.CartToJnt(joint_array(seed), goal, out)
        q = np.array(list(out))
        q += np.round(((self.high + self.low) / 2 - q) / math.tau) * math.tau
        if np.any(q < self.low) or np.any(q > self.high):
            return None
        frame = kdl.Frame()
        self.fk.JntToCart(joint_array(q), frame)
        error = kdl.diff(goal, frame)
        if error.vel.Norm() <= 0.00025 and error.rot.Norm() <= 0.003:
            return q
        return None


def waypoints(arm, source, dest, yaw, grasp_height, use_arc, object_yaw_change=None, scan_bottom=False):
    # Coordinates are the virtual grasp point. The three lists are lift, transfer, and descent.
    start = np.asarray(source) + [0.0, 0.0, grasp_height]
    end = np.asarray(dest) + [0.0, 0.0, grasp_height]
    if arm.name == "nero":
        departure, arrival = start[2] + 0.130, end[2] + 0.065
    else:
        height = max(start[2] + 0.065, end[2] + 0.065, 0.150 + grasp_height)
        departure = arrival = height
    up = [(np.r_[start[:2], z], yaw) for z in np.linspace(start[2], departure, 9)]
    base = np.array(list(arm.base.p))[:2]
    start_angle = math.atan2(start[1] - base[1], start[0] - base[0])
    end_angle = math.atan2(end[1] - base[1], end[0] - base[0])
    yaw_change = math.remainder(end_angle - start_angle, math.tau) if arm.name == "nero" and use_arc else 0.0
    if object_yaw_change is not None:
        yaw_change = object_yaw_change
    stops = [(np.r_[start[:2], departure], yaw)]
    if scan_bottom:
        pos = np.asarray(BOTTOM_SCAN) + [0, 0, grasp_height]
        angle = math.atan2(pos[1] - base[1], pos[0] - base[0])
        stops.append((pos, yaw + math.remainder(angle - start_angle, math.tau)))
    stops.append((np.r_[end[:2], arrival], yaw + yaw_change))
    across = []
    for (a, first_yaw), (b, last_yaw) in pairwise(stops):
        ray, other = a[:2] - base, b[:2] - base
        phi = math.atan2(ray[1], ray[0])
        delta = math.remainder(math.atan2(other[1], other[0]) - phi, math.tau)
        r0, r1 = np.linalg.norm(ray), np.linalg.norm(other)
        length = max(np.linalg.norm(b - a), max(r0, r1) * abs(delta) if use_arc else 0)
        turn = math.remainder(last_yaw - first_yaw, math.tau)
        n = max(1, math.ceil(length / 0.022), math.ceil(abs(turn) / math.radians(10)))
        for t in np.linspace(0, 1, n + 1)[1:]:
            point = (1 - t) * a + t * b
            if use_arc:
                theta = phi + t * delta
                point[:2] = base + ((1 - t) * r0 + t * r1) * np.array([math.cos(theta), math.sin(theta)])
            across.append((point, first_yaw + t * turn))
    down = [(np.r_[end[:2], z], yaw + yaw_change) for z in np.linspace(arrival, end[2], 8)[1:]]
    return up, across, down


def cartesian_solutions(arm, path, seeds):
    for reverse in (False, True):
        targets = path[::-1] if reverse else path
        for seed in seeds:
            q = arm.solve(*targets[0], seed)
            if q is None:
                continue
            steps = [q]
            for point, angle in targets[1:]:
                nxt = arm.solve(point, angle, q)
                if nxt is None or np.max(np.abs(nxt - q)) > 0.60:
                    break
                steps.append(nxt)
                q = nxt
            else:
                yield steps[::-1] if reverse else steps


class Planner:
    def __init__(self, node, rng, panda_tip_mm=None, buffer_layout="standard8"):
        self.node, self.rng = node, rng
        self.valid = node.create_client(GetStateValidity, "check_state_validity")
        self.motion = node.create_client(GetMotionPlan, "plan_kinematic_path")
        self.scene = node.create_client(ApplyPlanningScene, "apply_planning_scene")
        snapshot = node.create_client(GetPlanningScene, "get_planning_scene")
        for client in (self.valid, self.motion, self.scene, snapshot):
            if not client.wait_for_service(timeout_sec=40):
                raise RuntimeError(f"MoveIt service unavailable: {client.srv_name}")
        model = load_cell(panda_tip_mm, buffer_layout)
        self.nero_face_offset = g2_face_offset(model)
        self.arms = {name: Arm(name, model) for name in READY}
        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.WORLD_OBJECT_NAMES
        existing = self.call(snapshot, request).scene.world.collision_objects
        self.previous_ids = {obj.id for obj in existing if obj.id.startswith(PARCEL_PREFIX)}
        node.destroy_client(snapshot)

    def grasp_travel(self, arm, width):
        travel = width / 2 - (self.nero_face_offset if arm == "nero" else 0.0)
        if not -1e-8 <= travel <= OPEN[arm] + 1e-8:
            raise ValueError(
                f"{arm}: requested face separation {width * 1000:.1f} mm outside model limits"
            )
        return min(OPEN[arm], max(0.0, travel))

    def call(self, client, request, timeout=12):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        if not future.done() or future.result() is None:
            raise RuntimeError(f"MoveIt service failed: {client.srv_name}")
        return future.result()

    def obstacles(self, objects):
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = True
        request.scene.robot_state.is_diff = True
        ids = {part.collision_id for part, _, _ in objects}
        for name in self.previous_ids - ids:
            item = CollisionObject(id=name, operation=CollisionObject.REMOVE)
            request.scene.world.collision_objects.append(item)
        for part, bottom, yaw in objects:
            center = np.array(bottom) + [0, 0, part.size[2] / 2]
            request.scene.world.collision_objects.append(part.shape("tabletop", center, yaw))
        if not self.call(self.scene, request).success:
            raise RuntimeError("MoveIt rejected parcel occupancy")
        self.previous_ids = ids

    def free_path(self, arm, joints, start, end):
        request = GetMotionPlan.Request()
        motion = request.motion_plan_request
        names = arm_joints(arm)
        motion.start_state = robot_state(dict(joints, **dict(zip(names, start))))
        motion.group_name = arm + "_arm"
        motion.pipeline_id, motion.planner_id = "ompl", "RRTConnect"
        motion.num_planning_attempts, motion.allowed_planning_time = 2, 2.0
        motion.max_velocity_scaling_factor = motion.max_acceleration_scaling_factor = 0.65
        constraints = Constraints()
        constraints.joint_constraints = [
            JointConstraint(
                joint_name=n,
                position=float(v),
                tolerance_above=0.0001,
                tolerance_below=0.0001,
                weight=1.0,
            )
            for n, v in zip(names, end)
        ]
        motion.goal_constraints = [constraints]
        result = self.call(self.motion, request).motion_plan_response
        if result.error_code.val != 1:
            return None
        trajectory = result.trajectory.joint_trajectory
        order = [trajectory.joint_names.index(n) for n in names]
        if not trajectory.points:
            return None
        steps = [np.array([point.positions[i] for i in order]) for point in trajectory.points]
        return [np.array(start), *steps, np.array(end)]

    def collision_free(self, arm, joints, qs, attached=None):
        names = arm_joints(arm)
        for q in qs:
            state = robot_state(dict(joints, **dict(zip(names, q))), attached)
            request = GetStateValidity.Request(robot_state=state, group_name=arm + "_arm")
            if not self.call(self.valid, request).valid:
                return False
        return True

    def transfer(self, arm_name, joints, part, source, dest, source_yaw, others, target_yaw=None, *, scan_bottom=False):
        arm = self.arms[arm_name]
        self.obstacles(others)
        g = part.grasp_height
        if part.name.startswith("C"):
            angles = [math.radians(deg) for deg in (50, 230, -80, 100, 0, 90, 140, -40, 30, -150)]
        elif part.name.startswith("H"):
            # The jaws close along local Y. Align them with one of the six flat-face normals.
            angles = [source_yaw + math.pi / 6 + i * math.pi / 3 for i in (0, 3, 1, 4, 2, 5)]
        elif abs(part.size[0] - part.size[1]) < 0.001:
            angles = [source_yaw + i * math.pi / 2 for i in (0, 2, 1, 3)]
        else:
            angles = [source_yaw, source_yaw + math.pi]
        seeds = [READY[arm_name], (arm.low + arm.high) / 2]
        if arm_name == "panda":
            # Elbow-out seed for the close handoff. Every result still passes the scene checks.
            seeds.append((-0.56, -1.25, 1.35, -2.9, 1.35, 1.8, 1.08))
        seeds.extend(self.rng.uniform(arm.low, arm.high, (100, 7)))
        curves = (True,) if arm_name == "nero" else (False, True)
        change = None if target_yaw is None else math.remainder(target_yaw - source_yaw, math.tau)
        for use_arc, yaw in product(curves, angles):
            up, across, down = waypoints(arm, source, dest, yaw, g, use_arc, change, scan_bottom)
            path = up + across + down
            world_yaw = source_yaw + path[-1][1] - yaw
            attached = AttachedCollisionObject(link_name=arm.tip)
            attached.object = part.shape(arm.tip, [0.0, 0.0, g - part.size[2] / 2], yaw - source_yaw)
            attached.touch_links = (
                ["nero_g2_body", "nero_g2_finger_1", "nero_g2_finger_2", "nero_flange_link"]
                if arm_name == "nero"
                else ["panda_hand", "panda_leftfinger", "panda_rightfinger"]
            )
            closed = dict(joints, **{FINGERS[arm_name]: self.grasp_travel(arm_name, part.jaw_width)})
            for steps in cartesian_solutions(arm, path, seeds):
                # Check joint interpolation, including both endpoints and the attached parcel.
                dense = [steps[0]]
                for a, b in pairwise(steps):
                    count = max(1, math.ceil(np.max(np.abs(b - a)) / 0.075))
                    dense.extend(a + t * (b - a) for t in np.linspace(0, 1, count + 1)[1:])
                if not self.collision_free(arm_name, closed, dense, attached):
                    continue
                lift_end, descent_start = len(up) - 1, len(up) + len(across) - 1
                if not self.collision_free(
                    arm_name, joints, steps[: lift_end + 1] + steps[descent_start:]
                ):
                    continue
                # During the empty-arm transfers the parcel is stationary at its support.
                self.obstacles([*others, (part, source, source_yaw)])
                approach = self.free_path(arm_name, joints, READY[arm_name], steps[lift_end])
                self.obstacles([*others, (part, dest, world_yaw)])
                retreat = (
                    self.free_path(arm_name, joints, steps[descent_start], READY[arm_name])
                    if approach
                    else None
                )
                self.obstacles(others)
                if approach and retreat:
                    return (
                        approach,
                        steps[: lift_end + 1][::-1],
                        steps,
                        steps[descent_start:][::-1],
                        retreat,
                        yaw,
                        world_yaw,
                    )
        raise RuntimeError(f"No checked {arm_name} transfer for {part.name} from {source} to {dest}")
