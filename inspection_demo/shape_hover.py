"""Make a NERO hover target from a stationary D435 shape and preview it in MoveIt."""
import argparse
import json
import os
import subprocess
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import rclpy
import yaml
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String


BASE = "base_link"
OPTICAL = "d435_color_optical_frame"
VISION_TOPIC = "/inspection/shape_centers"
SCRIPTS = Path("/home/operator/environments/docker/cobot_design/ps_ws/src/nero_g2_calibration/scripts")
ALIGN = SCRIPTS / "run_moveit_calibration.sh"


def read_calibration(path):
    from scipy.spatial.transform import Rotation

    path = Path(path).expanduser()
    data = json.loads(path.read_text())
    if (data["schema_version"], data["base_frame"], data["optical_frame"]) != (1, BASE, OPTICAL):
        raise ValueError(f"보정 프레임은 {BASE} ← {OPTICAL}이어야 합니다.")
    t = np.asarray(data["base_to_optical"]["translation"], dtype=float)
    q = np.asarray(data["base_to_optical"]["quaternion_xyzw"], dtype=float)
    if (t.shape != (3,) or q.shape != (4,) or not np.isfinite(t).all() or
            not np.isfinite(q).all() or not np.isclose(np.linalg.norm(q), 1., atol=.001)):
        raise ValueError("보정 파일의 위치 또는 회전이 잘못됐습니다.")
    return Rotation.from_quat(q).as_matrix(), t


@dataclass
class PrismTarget:
    center: np.ndarray
    up: np.ndarray
    close: np.ndarray
    height: float
    width: float
    length: float

    @classmethod
    def from_object(cls, obj):
        if (obj.get("class") != "H" or obj.get("pose_kind") != "lying_hexagonal_prism" or
                not obj.get("metric_valid") or not obj.get("height_valid")):
            raise ValueError("깊이로 확인된 누운 육각기둥 대기")
        center, up, axis, close = (np.asarray(obj[key], dtype=float) for key in
                ("grasp_center_camera_mm", "support_normal_camera", "prism_axis_camera",
                 "grasp_closing_axis_camera"))
        if any(v.shape != (3,) or not np.isfinite(v).all() for v in (center, up, axis, close)):
            raise ValueError("물림중심 또는 방향 벡터가 잘못됐습니다.")
        basis = np.column_stack((close, axis, up))
        if center[2] <= 0 or not np.allclose(basis.T @ basis, np.eye(3), atol=.02):
            raise ValueError("파지축과 받침면 법선이 직교하지 않습니다.")
        height, half, width, length = (float(obj[key]) for key in
                ("height_mm", "grasp_height_mm", "grasp_width_mm", "prism_length_mm"))
        if (not np.isfinite([height, half, width, length]).all() or min(height, width, length) <= 0 or
                abs(half-height/2) > .2):
            raise ValueError("물체 치수와 절반 높이를 확인하세요.")
        return cls(center, up/np.linalg.norm(up), close/np.linalg.norm(close), height, width, length)

    def poses(self, rotation, translation_m, clearance_mm, contact_to_tip_mm):
        up = rotation @ self.up
        if up[2] < np.cos(np.deg2rad(20)):
            raise ValueError("받침면 위쪽과 NERO 기준축 차이가 큽니다. 보정 파일을 확인하세요.")
        close = rotation @ self.close
        close -= up * np.dot(up, close)
        close /= np.linalg.norm(close)
        if close[np.argmax(np.abs(close))] < 0:
            close = -close
        contact = np.eye(4)
        contact[:3, :3] = np.column_stack((close, np.cross(-up, close), -up))
        contact[:3, 3] = rotation @ self.center / 1000 + translation_m
        approach = contact.copy()
        approach[:3, 3] += up * (self.height/2 + clearance_mm) / 1000
        if contact_to_tip_mm is None:
            return contact, approach, None
        if not np.isfinite(contact_to_tip_mm) or not 0 <= contact_to_tip_mm < self.height/2:
            raise ValueError("물림중심에서 끝까지 거리가 절반 높이보다 작아야 합니다.")
        tip = contact.copy()
        tip[:3, 3] -= up * contact_to_tip_mm / 1000
        return contact, approach, tip


class StationaryShape(Node):
    def __init__(self, family, grasp=False):
        super().__init__("nero_shape_hover_observer")
        self.family = family
        self.grasp = grasp
        self.recent = deque(maxlen=5)
        self.last_stamp = 0
        self.reason = "형상 검출 토픽 대기"
        self.create_subscription(String, VISION_TOPIC, self.observe, 1)

    def observe(self, msg):
        try:
            report = json.loads(msg.data)
            if report["frame_id"] != OPTICAL:
                raise ValueError("D435 영상 좌표계 확인 필요")
            stamp_ns = int(report["stamp_ns"])
            age_ns = self.get_clock().now().nanoseconds - stamp_ns
            max_age_ns = 800_000_000 if self.grasp else 400_000_000
            if not -50_000_000 <= age_ns <= max_age_ns or stamp_ns <= self.last_stamp:
                return
            self.last_stamp = stamp_ns
            visible = [o for o in report["objects"] if self.family in (None, o["class"])]
            if len(visible) != 1:
                raise ValueError(f"목표 형상 수 {len(visible)}개. 영역에 목표 한 개를 두세요.")
            obj = visible[0]
            if not obj.get("height_valid"):
                raise ValueError(obj.get("height_reason", "윗면 깊이 확인 대기"))
            prism = PrismTarget.from_object(obj) if self.grasp else None
            center = prism.center if prism else np.asarray(obj.get("hover_top_camera_mm"), dtype=float)
            if center.shape != (3,) or not np.isfinite(center).all() or center[2] <= 0:
                reason = obj.get("reason", "깊이로 확인한 윗면 중심 없음")
                raise ValueError(f"윗면 좌표 대기 · {reason}")
        except (KeyError, ValueError, TypeError) as error:
            self.recent.clear()
            self.reason = str(error)
            return

        family = obj["class"]
        if self.recent:
            old_stamp, old_family, anchor, old = self.recent[0]
            changed = prism and (abs(np.dot(old.close, prism.close)) < np.cos(np.deg2rad(8)) or
                    np.dot(old.up, prism.up) < np.cos(np.deg2rad(5)) or
                    max(abs(old.height-prism.height), abs(old.width-prism.width),
                        abs(old.length-prism.length)) > 5.)
            window_ns = 2_000_000_000 if self.grasp else 500_000_000
            if (family != old_family or stamp_ns-old_stamp > window_ns or
                    np.linalg.norm(center-anchor) > 8. or changed):
                self.recent.clear()
        self.recent.append((stamp_ns, family, center, prism))
        self.reason = "연속 정지 좌표 수집 중"

    def target(self, timeout=12.):
        deadline = time.monotonic()+timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.1)
            if len(self.recent) == self.recent.maxlen:
                _, family, _, prism = self.recent[-1]
                points = [item[2] for item in self.recent]
                return family, prism if self.grasp else np.median(points, axis=0)
        raise RuntimeError(self.reason)


def require_mock_controller():
    context = Context()
    rclpy.init(args=[], context=context, domain_id=114)
    node = Node("nero_shape_preview_check", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    try:
        end = time.monotonic()+3.
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=.1)
            names = {name for name, _ in node.get_node_names_and_namespaces()}
            if names & {"agx_arm_ctrl_single_node", "agx_arm_control_gate"} or node.count_publishers("/feedback/arm_status"):
                raise RuntimeError("미리보기 도메인에 실물 노드가 있습니다.")
            if {"move_group", "controller_manager"} <= names and node.count_publishers("/nero_preview/joint_states"):
                return
        raise RuntimeError("먼저 preview-align으로 격리 MoveIt을 실행하세요.")
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown(context=context)


def xyz_args(target_mm):
    return [arg for axis, value in zip("xyz", target_mm) for arg in (f"--{axis}-mm", f"{value:.2f}")]


def preview_motion(target_mm, move):
    # align-target --preview forces the mock controller's separate DDS domain 114.
    require_mock_controller()
    command = [str(ALIGN), "align-target", "--preview", *xyz_args(target_mm)]
    if move:
        command.append("--execute")
        return subprocess.run(command, input="EXECUTE\n", text=True, check=False).returncode
    return subprocess.run(command, check=False).returncode


def prism_mesh(prism):
    from geometry_msgs.msg import Point
    from shape_msgs.msg import Mesh, MeshTriangle

    # Flat face on the support. The widest pair of vertices is at half height.
    x, y, z = np.array([prism.width, prism.length, prism.height])/2000
    ring = [(x, 0.), (x/2, z), (-x/2, z), (-x, 0.), (-x/2, -z), (x/2, -z)]
    vertices = [Point(x=u, y=v, z=w) for v in (-y, y) for u, w in ring]
    faces = []
    for i in range(1, 5):
        faces.extend([(0, i, i+1), (6, i+7, i+6)])
    for i in range(6):
        j = (i+1) % 6
        faces.extend([(i, i+6, j), (j, i+6, j+6)])
    return Mesh(vertices=vertices, triangles=[MeshTriangle(vertex_indices=f) for f in faces])


def preview_prism(node, prism, contact, approach, tip, closed_gap_mm):
    """Plan both segments in a per-request scene. Only publish a display trajectory."""
    from copy import deepcopy
    from xml.etree import ElementTree as ET
    from moveit_msgs.action import MoveGroup
    from moveit_msgs.msg import (BoundingVolume, CollisionObject, Constraints, DisplayTrajectory, JointConstraint, MoveItErrorCodes,
                                 OrientationConstraint, PositionConstraint, RobotState)
    from moveit_msgs.srv import GetCartesianPath
    from rcl_interfaces.srv import GetParameters
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from shape_msgs.msg import SolidPrimitive
    from std_msgs.msg import Header
    from field_pick import collision, pose
    from field_runtime import ARM, ARM_JOINTS, FINGERS, G2, JAWS, measured_positions
    from grasp_model import BARE_TCP_Z

    def wait(future, timeout):
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done() or future.result() is None:
            raise RuntimeError("MoveIt 계획 응답 시간 초과")
        return future.result()

    params = node.create_client(GetParameters, '/move_group/get_parameters')
    if not params.wait_for_service(timeout_sec=3.):
        raise RuntimeError("nero-g2-moveit의 MoveIt 계획 서비스를 확인하세요.")
    result = wait(params.call_async(GetParameters.Request(names=['robot_description', 'use_sim_time'])), 3.)
    root = ET.fromstring(result.values[0].string_value)
    tcp = root.find("joint[@name='tcp_joint']/origin")
    if (result.values[1].bool_value or tcp is None or
            root.findtext('ros2_control/hardware/plugin') != 'topic_based_ros2_control/TopicBasedSystem' or
            not np.allclose(np.fromstring(tcp.get('xyz'), sep=' '), [0, 0, BARE_TCP_Z]) or
            any(root.find(f"link[@name='{name}']/collision") is None or
                root.find(f"link[@name='{name}']/collision[@name='pickup_tip_collision']") is not None
                for name in FINGERS)):
        raise ValueError("nero-g2-moveit의 무팁 G2 모델을 확인하세요.")

    feedback = {}
    for topic in (ARM, G2):
        node.create_subscription(JointState, topic, lambda msg, t=topic: feedback.update({t: msg}),
                                 qos_profile_sensor_data)
    stop = time.monotonic()+3.
    while time.monotonic() < stop:
        rclpy.spin_once(node, timeout_sec=.05)
        try:
            arm, stroke = measured_positions(node, feedback.get(ARM), feedback.get(G2))
            break
        except ValueError:
            pass
    else:
        raise RuntimeError("NERO와 G2의 최신 관절 피드백이 필요합니다.")
    gap_mm = closed_gap_mm + stroke*1000
    # 2 mm per jaw allows for the position-constraint tolerance of this preview.
    if gap_mm < prism.width + 4.:
        raise ValueError(f"현재 무팁 개도 {gap_mm:.1f} mm · 계획에 필요한 폭 {prism.width:.1f} + 여유 4 mm")
    js = JointState(name=list(ARM_JOINTS + JAWS), position=[*arm.tolist(), stroke/2, stroke/2])
    state = RobotState(joint_state=js, is_diff=True)
    floor = contact.copy()
    floor[:3, 3] += contact[:3, 2] * (prism.height/2000 + .025)
    item = CollisionObject(header=Header(frame_id=BASE), id='prism_preview_object',
                           meshes=[prism_mesh(prism)], mesh_poses=[pose(contact)])
    item.pose.orientation.w = 1.
    objects = [item,
               collision("prism_preview_support", SolidPrimitive.BOX,
                         [prism.width/1000+.12, prism.length/1000+.12, .05], floor)]
    header = Header(frame_id=BASE)
    client = ActionClient(node, MoveGroup, '/move_action')
    display = node.create_publisher(DisplayTrajectory, '/display_planned_path', 1)
    if not client.wait_for_server(timeout_sec=3.):
        raise RuntimeError("MoveGroup 계획 서버를 찾지 못했습니다.")

    def constraint(region_pose, primitive):
        return PositionConstraint(header=header, link_name='tcp_link', weight=1.,
                constraint_region=BoundingVolume(primitives=[primitive], primitive_poses=[pose(region_pose)]))

    def plan(start, target, previous=None):
        goal = MoveGroup.Goal()
        opts, motion = goal.planning_options, goal.request
        opts.plan_only = True
        opts.planning_scene_diff.is_diff = opts.planning_scene_diff.robot_state.is_diff = True
        opts.planning_scene_diff.world.collision_objects = objects
        motion.group_name, motion.pipeline_id, motion.start_state = 'arm', 'ompl', start
        motion.allowed_planning_time, motion.num_planning_attempts = 5., 3
        motion.max_velocity_scaling_factor = motion.max_acceleration_scaling_factor = .1
        orientation = OrientationConstraint(header=header, link_name='tcp_link', weight=1.,
                orientation=pose(target).orientation, absolute_x_axis_tolerance=.015,
                absolute_y_axis_tolerance=.015, absolute_z_axis_tolerance=.02)
        point = constraint(target, SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[.001]))
        motion.goal_constraints = [Constraints(position_constraints=[point], orientation_constraints=[orientation])]
        if previous is not None:
            # Seed the OMPL goal on the same IK branch as the approach. This
            # Cartesian query uses the live scene; OMPL checks the added prism
            # and support geometry for the whole path before displaying it.
            cart = node.create_client(GetCartesianPath, '/compute_cartesian_path')
            if not cart.wait_for_service(timeout_sec=3.):
                raise RuntimeError("MoveIt 직선 경로 서비스를 찾지 못했습니다.")
            req = GetCartesianPath.Request(header=header, start_state=start, group_name='arm',
                    link_name='tcp_link', waypoints=[pose(target)], max_step=.004,
                    jump_threshold=3., revolute_jump_threshold=.15, avoid_collisions=True)
            path = wait(cart.call_async(req), 10.)
            joints = path.solution.joint_trajectory
            if (path.fraction < .999999 or path.error_code.val != MoveItErrorCodes.SUCCESS or
                    not joints.points or set(joints.joint_names) != set(ARM_JOINTS)):
                raise RuntimeError(f"하강 직선 경로가 {path.fraction:.1%}에서 멈췄습니다.")
            motion.goal_constraints[0].joint_constraints = [
                JointConstraint(joint_name=name, position=q, tolerance_above=.0002,
                                tolerance_below=.0002, weight=1.)
                for name, q in zip(joints.joint_names, joints.points[-1].positions)]
            midpoint = target.copy()
            midpoint[:3, 3] = (previous[:3, 3] + target[:3, 3])/2
            distance = np.linalg.norm(previous[:3, 3]-target[:3, 3])
            region = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[.008, .008, distance+.004])
            motion.path_constraints = Constraints(position_constraints=[constraint(midpoint, region)],
                                                  orientation_constraints=[orientation])
        handle = wait(client.send_goal_async(goal), 5.)
        if not handle.accepted:
            raise RuntimeError("MoveGroup이 계획 요청을 거부했습니다.")
        result = wait(handle.get_result_async(), 22.).result
        trajectory = result.planned_trajectory
        if result.error_code.val != MoveItErrorCodes.SUCCESS or not trajectory.joint_trajectory.points:
            raise RuntimeError(f"{'하강' if previous is not None else '접근'} 계획 실패 · MoveIt 코드 {result.error_code.val}")
        return trajectory

    print("RViz에 구간별 계획 후보를 표시합니다. 전체 경로 검사는 마지막 구간까지 진행합니다.", flush=True)
    trajectories = [plan(state, approach)]
    predicted = deepcopy(state)
    previous = approach
    displacement = tip[:3, 3] - approach[:3, 3]
    # Short segments keep joint interpolation close to the measured surface normal.
    steps = int(np.ceil(np.linalg.norm(displacement)/.035))
    for i in range(1, steps+1):
        last = trajectories[-1].joint_trajectory
        end = dict(zip(last.joint_names, last.points[-1].positions))
        if not set(ARM_JOINTS).issubset(end):
            raise RuntimeError("계획 끝점의 NERO 관절값을 확인하세요.")
        predicted.joint_state.position = [end.get(name, value) for name, value in zip(js.name, js.position)]
        target = tip.copy()
        target[:3, 3] = approach[:3, 3] + (i/steps)*displacement
        trajectories.append(plan(predicted, target, previous))
        previous = target
    display.publish(DisplayTrajectory(trajectory_start=state, trajectory=trajectories))
    rclpy.spin_once(node, timeout_sec=.2)
    print("전체 경로 계획 완료 · 육각기둥과 국소 받침면을 포함한 접근·하강 궤적을 RViz 표시 토픽에 발행")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--shape", choices=("B", "C", "H"))
    parser.add_argument("--calibration", type=Path, help="보정 JSON 경로. 생략하면 field_setup.yaml의 선택값")
    parser.add_argument("--clearance-mm", type=float, help="도형 윗면 위에서 멈출 수직 거리")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--preview", action="store_true", help="격리 MoveIt에 접근 계획 표시")
    mode.add_argument("--preview-move", action="store_true", help="격리 MoveIt의 가상 NERO로 접근")
    mode.add_argument("--grasp-target", action="store_true", help="누운 육각기둥의 절반 높이 물림중심과 방향 표시")
    mode.add_argument("--plan-grasp", action="store_true", help="무팁 G2의 접근·절반 높이 하강 계획을 RViz에 표시")
    parser.add_argument("--contact-to-tip-mm", type=float, help="무팁 죠 물림중심에서 맨 끝까지 도구 +Z 거리(mm)")
    parser.add_argument("--closed-gap-mm", type=float, help="G2 스트로크 0 mm일 때 현장에서 확인한 죠 안쪽 간격(mm)")
    args = parser.parse_args()
    grasp = args.grasp_target or args.plan_grasp
    if grasp and args.shape not in (None, "H"):
        parser.error("절반 높이 목표는 H로 분류한 누운 육각기둥에 적용됩니다.")
    if args.plan_grasp and (args.contact_to_tip_mm is None or args.closed_gap_mm is None or
                            not np.isfinite(args.closed_gap_mm) or args.closed_gap_mm < 0):
        parser.error("무팁 G2 실측 --contact-to-tip-mm와 --closed-gap-mm를 지정하세요.")
    if args.plan_grasp and os.environ.get('ROS_DISTRO') != 'humble':
        parser.error("실물 MoveIt 계획은 run_field.sh shape-grasp-plan으로 실행하세요.")
    cfg = yaml.safe_load(Path(__file__).with_name("field_setup.yaml").read_text())
    calibration_path = args.calibration or cfg["calibration_file"]
    if not calibration_path:
        parser.error("--calibration으로 확인할 보정 결과를 지정하거나 field_setup.yaml에서 선택하세요.")
    clearance = args.clearance_mm if args.clearance_mm is not None else cfg["hover_above_top_mm"]
    if not isinstance(clearance, (int, float)) or not np.isfinite(clearance) or clearance <= 0:
        parser.error("윗면 위 수직 거리는 유한한 양수 mm여야 합니다.")
    rotation, translation_m = read_calibration(calibration_path)

    rclpy.init(args=[])
    node = StationaryShape("H" if grasp else args.shape, grasp)
    try:
        family, observation = node.target()
        if grasp:
            prism = observation
            contact, approach, tip = prism.poses(rotation, translation_m, clearance, args.contact_to_tip_mm)
            closing = contact[:3, 0]
            yaw = np.degrees(np.arctan2(closing[1], closing[0])) % 180
            print(f"보정 결과 {calibration_path}")
            print(f"누운 육각기둥 · 높이 {prism.height:.1f} mm · 물림 높이 {prism.height/2:.1f} mm")
            print(f"물림중심 ({BASE}, mm) {np.round(1000*contact[:3,3], 1)} · 닫힘축 yaw {yaw:.1f}° (180° 주기)")
            print(f"접근 TCP ({BASE}, mm) {np.round(1000*approach[:3,3], 1)} · 물체 폭 {prism.width:.1f} mm")
            if tip is not None:
                print(f"하강 TCP ({BASE}, mm) {np.round(1000*tip[:3,3], 1)}")
            if args.plan_grasp:
                floor_gap = prism.height/2 - args.contact_to_tip_mm
                min_gap = float(cfg["tip_above_support_mm"])
                if not np.isfinite(min_gap) or min_gap <= 0 or floor_gap < min_gap:
                    raise ValueError(f"예상 바닥 여유 {floor_gap:.1f} mm · 설정된 최소 여유 {min_gap:g} mm 확인")
                preview_prism(node, prism, contact, approach, tip, args.closed_gap_mm)
            return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    optical_mm = observation
    top_mm = rotation @ optical_mm + 1000*translation_m
    target_mm = top_mm + np.array([0., 0., clearance])

    print(f"보정 결과 {calibration_path}")
    print(f"{family} 윗면 ({OPTICAL}, mm) {np.round(optical_mm, 1)}")
    print(f"{family} 윗면 ({BASE}, mm) {np.round(top_mm, 1)}")
    print(f"G2 하향 TCP 목표 ({BASE}, mm) {np.round(target_mm, 1)} · 윗면 위 {clearance:g} mm", flush=True)
    if args.preview or args.preview_move:
        return preview_motion(target_mm, args.preview_move)
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (KeyError, ValueError, OSError, RuntimeError) as error:
        raise SystemExit(str(error))
