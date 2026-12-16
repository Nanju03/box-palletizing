#!/usr/bin/env python3
"""Plan a downward NERO G2 pose at the inspection-table alignment point."""

import argparse
import math
import sys
import time
from pathlib import Path
from uuid import uuid4
from xml.etree import ElementTree as ET

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Point, Pose, Quaternion
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import (
    BoundingVolume,
    Constraints,
    DisplayTrajectory,
    MoveItErrorCodes,
    OrientationConstraint,
    PositionConstraint,
    RobotState,
)
from moveit_msgs.srv import GetMotionPlan
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener
from unique_identifier_msgs.msg import UUID

from add_moveit_tool import ALIGNMENT_CELL_MODEL


BASE_FRAME = "base_link"
TOOL_FRAME = "tcp_link"
ALIGNMENT_FRAME = "g2_alignment_tip"
EXECUTE_ACTION = "/execute_trajectory"


def cad_target_mm():
    root = ET.parse(Path(ALIGNMENT_CELL_MODEL)).getroot()

    def fixed_origin(name, parent, child):
        joint = root.find(f".//joint[@name='{name}']")
        if (
            joint is None or joint.get("type") != "fixed"
            or joint.find("parent").get("link") != parent
            or joint.find("child").get("link") != child
        ):
            raise ValueError(f"Unexpected CAD joint · {name}")
        origin = joint.find("origin")
        xyz = tuple(map(float, origin.get("xyz", "0 0 0").split()))
        rpy = tuple(map(float, origin.get("rpy", "0 0 0").split()))
        if len(xyz) != 3 or not all(map(math.isfinite, xyz)) or rpy != (0.0, 0.0, 0.0):
            raise ValueError(f"Expected a finite, unrotated CAD origin · {name}")
        return xyz

    arm = fixed_origin("nero_base_link_mount", "tabletop", "nero_base_link")
    table = fixed_origin("turntable_base_joint", "tabletop", "turntable_base")
    station = fixed_origin("station_input_joint", "turntable_base", "station_input")
    return 1000 * (table[0] - arm[0]), 1000 * (table[1] - arm[1]), 1000 * (table[2] + station[2] - arm[2]), 1000 * arm[2]


def parse_target():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--x-mm", type=float, help="Override the target X in base_link")
    parser.add_argument("--y-mm", type=float, help="Override the target Y in base_link")
    height = parser.add_mutually_exclusive_group()
    height.add_argument("--z-mm", type=float, help="Override the target Z in base_link")
    height.add_argument("--table-height-mm", type=float, help="Measured height above the tabletop")
    parser.add_argument("--execute", action="store_true", help="Prompt before executing the displayed plan")
    args = parser.parse_args()
    try:
        cad_x, cad_y, cad_z, base_height = cad_target_mm()
    except (OSError, ET.ParseError, ValueError, AttributeError) as error:
        parser.error(str(error))
    x = cad_x if args.x_mm is None else args.x_mm
    y = cad_y if args.y_mm is None else args.y_mm
    z = cad_z if args.z_mm is None else args.z_mm
    if args.table_height_mm is not None:
        z = args.table_height_mm - base_height
    if not all(map(math.isfinite, (x, y, z))):
        parser.error("Coordinates must be finite millimetre values")
    return (x, y, z), args.execute


def fresh_alignment_tip(node, transforms, after_ns=0):
    try:
        tip = transforms.lookup_transform(BASE_FRAME, ALIGNMENT_FRAME, Time())
    except TransformException:
        return None
    stamp_ns = Time.from_msg(tip.header.stamp).nanoseconds
    age_ns = node.get_clock().now().nanoseconds - stamp_ns
    if stamp_ns > after_ns and -50_000_000 <= age_ns <= 500_000_000:
        return tip.transform
    return None


def require_alignment_model(node, transforms):
    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline:
        if fresh_alignment_tip(node, transforms) is not None:
            return
        rclpy.spin_once(node, timeout_sec=0.1)
    raise RuntimeError(f"검사대 정렬용 G2 모델과 최신 관절 피드백이 필요해요 · {ALIGNMENT_FRAME} TF 확인 실패")


def wait_result(node, future, timeout, label):
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        raise TimeoutError(f"{label} 응답 시간 초과")
    return future.result()


def plan(node, target_mm):
    planner = node.create_client(GetMotionPlan, "/plan_kinematic_path")
    if not planner.wait_for_service(timeout_sec=3.0):
        raise RuntimeError("MoveIt 계획 서비스를 찾을 수 없어요")

    x, y, z = (value / 1000 for value in target_mm)
    header = Header(frame_id=BASE_FRAME)
    goal_position = PositionConstraint(
        header=header,
        link_name=TOOL_FRAME,
        constraint_region=BoundingVolume(
            primitives=[SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.001])],
            primitive_poses=[Pose(position=Point(x=x, y=y, z=z), orientation=Quaternion(w=1.0))],
        ),
        weight=1.0,
    )
    goal_orientation = OrientationConstraint(
        header=header,
        link_name=TOOL_FRAME,
        orientation=Quaternion(x=1.0, w=0.0),
        absolute_x_axis_tolerance=0.01,
        absolute_y_axis_tolerance=0.01,
        absolute_z_axis_tolerance=0.01,
        parameterization=OrientationConstraint.ROTATION_VECTOR,
        weight=1.0,
    )
    request = GetMotionPlan.Request()
    motion = request.motion_plan_request
    motion.group_name = "arm"
    motion.start_state = RobotState(is_diff=True)
    motion.goal_constraints = [
        Constraints(position_constraints=[goal_position], orientation_constraints=[goal_orientation])
    ]
    motion.num_planning_attempts = 3
    motion.allowed_planning_time = 6.0
    motion.max_velocity_scaling_factor = 0.1
    motion.max_acceleration_scaling_factor = 0.1
    response = wait_result(node, planner.call_async(request), 15.0, "MoveIt 계획").motion_plan_response
    if response.error_code.val != MoveItErrorCodes.SUCCESS or not response.trajectory.joint_trajectory.points:
        raise RuntimeError(f"MoveIt 계획 실패 · 오류 코드 {response.error_code.val}")
    return response


def cancel_execution(node, goal_id):
    cancel = node.create_client(CancelGoal, EXECUTE_ACTION + "/_action/cancel_goal")
    request = CancelGoal.Request()
    request.goal_info.goal_id = goal_id
    try:
        if not cancel.wait_for_service(timeout_sec=1.0):
            raise RuntimeError("취소 서비스 연결 실패")
        result = wait_result(node, cancel.call_async(request), 3.0, "궤적 취소")
        if result.return_code != CancelGoal.Response.ERROR_NONE or not result.goals_canceling:
            raise RuntimeError(f"취소 미확인 · 오류 코드 {result.return_code}")
        print("MoveIt 취소 요청 접수 · 실제 팔 정지를 현장에서 확인하세요", file=sys.stderr)
    except (RuntimeError, TimeoutError) as error:
        print(f"{error} · 현장 정지 수단으로 팔의 실제 정지를 확인하세요", file=sys.stderr)


def execute(node, trajectory):
    action = ActionClient(node, ExecuteTrajectory, EXECUTE_ACTION)
    if not action.wait_for_server(timeout_sec=3.0):
        raise RuntimeError("MoveIt 궤적 실행 서버를 찾을 수 없어요")

    goal_id = UUID(uuid=list(uuid4().bytes))
    duration = trajectory.joint_trajectory.points[-1].time_from_start
    timeout = min(120.0, duration.sec + duration.nanosec / 1e9 + 15.0)
    try:
        goal_future = action.send_goal_async(ExecuteTrajectory.Goal(trajectory=trajectory), goal_uuid=goal_id)
        handle = wait_result(node, goal_future, 5.0, "궤적 실행 요청")
        if not handle.accepted:
            raise RuntimeError("MoveIt이 궤적 실행 요청을 거부했어요")
        result = wait_result(node, handle.get_result_async(), timeout, "궤적 실행")
    except (TimeoutError, KeyboardInterrupt):
        cancel_execution(node, goal_id)
        raise
    if result.status != GoalStatus.STATUS_SUCCEEDED or result.result.error_code.val != MoveItErrorCodes.SUCCESS:
        raise RuntimeError(
            f"MoveIt 궤적 실행 실패 · 상태 {result.status}, 오류 코드 {result.result.error_code.val}"
        )
    return node.get_clock().now().nanoseconds


def verify_tip_arrival(node, transforms, target_mm, after_ns):
    target_m = tuple(value / 1000.0 for value in target_mm)
    deadline = time.monotonic() + 3.0
    latest = None
    while time.monotonic() < deadline:
        tip = fresh_alignment_tip(node, transforms, after_ns)
        if tip is not None:
            xyz = (tip.translation.x, tip.translation.y, tip.translation.z)
            rotation = tip.rotation
            norm = math.hypot(rotation.x, rotation.y, rotation.z, rotation.w)
            if math.isfinite(norm) and norm > 0.0:
                # The quaternion dot product with the downward pose (1,0,0,0)
                # is x after normalization. Absolute value handles q and -q.
                angle = 2.0 * math.acos(min(1.0, abs(rotation.x) / norm))
                distance = math.dist(xyz, target_m)
                latest = f"위치 오차 {distance * 1000:.1f} mm, 자세 오차 {angle:.3f} rad"
                if distance <= 0.002 and angle <= 0.025:
                    print(f"실행 직후 G2 TF 목표 확인 · {latest}")
                    print("검사대에 접근하기 전에 실제 팔의 정지 상태를 현장에서 확인하세요")
                    return
        rclpy.spin_once(node, timeout_sec=0.1)
    detail = latest or "실행 이후의 최신 끝단 TF 없음"
    raise RuntimeError(f"MoveIt 실행 응답 성공 · 끝단 확인 실패 ({detail})")


def main():
    target_mm, execute_requested = parse_target()
    target = ", ".join(f"{value:.1f}" for value in target_mm)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("nero_inspection_alignment")
    display = node.create_publisher(
        DisplayTrajectory, "/display_planned_path", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    )
    transforms = Buffer()
    listener = TransformListener(transforms, node)
    try:
        print(f"목표 G2 끝점 · {BASE_FRAME} XYZ ({target}) mm, 수직 아래")
        require_alignment_model(node, transforms)
        response = plan(node, target_mm)
        display.publish(
            DisplayTrajectory(trajectory_start=response.trajectory_start, trajectory=[response.trajectory])
        )
        time.sleep(0.3)
        print("MoveIt 계획 성공 · RViz에서 계획 경로를 확인하세요")
        if not execute_requested:
            return 0
        if input("실행하려면 EXECUTE 입력 > ").strip() != "EXECUTE":
            print("계획 확인 종료")
            return 0
        require_alignment_model(node, transforms)
        finished_ns = execute(node, response.trajectory)
        verify_tip_arrival(node, transforms, target_mm, finished_ns)
        return 0
    except (RuntimeError, TimeoutError, EOFError, KeyboardInterrupt) as error:
        print(str(error) or "검사대 정렬 중단", file=sys.stderr)
        return 1
    finally:
        listener.unregister()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
