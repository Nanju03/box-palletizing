"""Use the vendor NERO MoveIt model with a measured controller start state."""

import math
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import time

import rclpy
from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnShutdown
from launch.logging import get_logger
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from add_moveit_tool import CHECKERBOARD_MODEL, apply_alignment_model, apply_checkerboard_model

JOINTS = [f"joint{index}" for index in range(1, 8)]
FEEDBACK_TOPIC = "/feedback/joint_states"
CONTROL_TOPIC = "/control/joint_states"
PREVIEW_TOPIC = "/nero_preview/joint_states"


def measured_positions():
    """Read one fresh, complete hardware JointState; never seed with zeros on failure."""
    ros_context = rclpy.Context()
    rclpy.init(context=ros_context, args=[], signal_handler_options=SignalHandlerOptions.NO)
    probe = rclpy.create_node("nero_controller_seed", context=ros_context)
    measured = None

    def receive(message):
        nonlocal measured
        positions = dict(zip(message.name, message.position))
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        age = time.time() - stamp
        if -0.05 <= age <= 0.5 and all(
            joint in positions and math.isfinite(positions[joint]) for joint in JOINTS
        ):
            measured = {joint: positions[joint] for joint in JOINTS}

    probe.create_subscription(JointState, FEEDBACK_TOPIC, receive, qos_profile_sensor_data)
    executor = SingleThreadedExecutor(context=ros_context)
    executor.add_node(probe)
    deadline = time.monotonic() + 15.0
    try:
        while measured is None and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.2)
    finally:
        executor.shutdown()
        probe.destroy_node()
        rclpy.shutdown(context=ros_context)

    if measured is None:
        raise RuntimeError(f"No fresh seven-joint data on {FEEDBACK_TOPIC}; controller not started")
    return measured


def start_moveit(context):
    live = LaunchConfiguration("mode").perform(context) in ("moveit", "live")
    alignment = LaunchConfiguration("tool_model").perform(context) == "alignment"
    if live:
        initial = measured_positions()
    else:
        # A deliberately nonzero, nonsingular pose to exercise the same initialization.
        initial = dict(zip(JOINTS, (0.08, 0.25, -0.1, 0.0, 0.0, 0.0, 0.0)))
    get_logger("nero_calibration").info(f"Controller seed (rad): {initial}")

    staging = TemporaryDirectory(prefix="nero-moveit-calibration-")
    work = Path(staging.name)
    initial_yaml = work / "initial_positions.yaml"
    initial_yaml.write_text(yaml.safe_dump({"initial_positions": initial}))

    vendor = get_package_share_path("agx_arm_moveit")
    model = {"arm_type": "nero", "effector_type": "none", "revo2_type": "left"}
    config = (
        MoveItConfigsBuilder("agx_arm", package_name="agx_arm_moveit")
        .robot_description(
            file_path="config/agx_arm.urdf.xacro",
            mappings={**model, "initial_positions_file": str(initial_yaml)},
        )
        .robot_description_semantic(file_path="config/agx_arm.srdf.xacro", mappings=model)
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers_none.yaml")
        .to_moveit_configs()
    )
    apply_tool = apply_alignment_model if alignment else apply_checkerboard_model
    description, semantic = apply_tool(
        config.robot_description["robot_description"],
        config.robot_description_semantic["robot_description_semantic"],
    )
    config.robot_description["robot_description"] = description
    config.robot_description_semantic["robot_description_semantic"] = semantic
    config.trajectory_execution["moveit_simple_controller_manager"]["arm_controller"]["joints"] = JOINTS
    config.trajectory_execution["trajectory_execution.allowed_start_tolerance"] = 0.01

    controller_yaml = work / "controllers.yaml"
    controller_yaml.write_text(yaml.safe_dump({
        "controller_manager": {"ros__parameters": {
            "update_rate": 200,
            "arm_controller": {"type": "joint_trajectory_controller/JointTrajectoryController"},
            "joint_state_broadcaster": {"type": "joint_state_broadcaster/JointStateBroadcaster"},
        }},
        "arm_controller": {"ros__parameters": {
            "joints": JOINTS,
            "command_interfaces": ["position"],
            "state_interfaces": ["position", "velocity"],
        }},
    }))
    command_topic = CONTROL_TOPIC if live else PREVIEW_TOPIC
    feedback_remap = [("joint_states", FEEDBACK_TOPIC if live else PREVIEW_TOPIC)]

    manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[str(controller_yaml)],
        remappings=[("joint_states", command_topic)],
        output="screen",
    )
    controllers = [
        manager,
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["joint_state_broadcaster", "arm_controller", "--controller-manager-timeout", "20"],
            output="screen",
        ),
    ]
    if live:
        controllers.append(Node(
            package="agx_arm_moveit",
            executable="agx_arm_control_gate",
            parameters=[{"status_topics": ["arm_controller/follow_joint_trajectory/_action/status"]}],
            output="screen",
        ))

    def cleanup(_context):
        # Keep controller parameters available for the whole session.
        staging.cleanup()

    actions = [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[config.robot_description],
            remappings=feedback_remap,
            output="screen",
        ),
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            parameters=[config.to_dict(), {"publish_robot_description_semantic": True}],
            remappings=feedback_remap,
            output="screen",
        ),
        *controllers,
    ]
    if LaunchConfiguration("use_rviz").perform(context) == "true":
        rviz_config = yaml.safe_load((vendor / "config" / "moveit.rviz").read_text())
        rviz_scene = rviz_config["Visualization Manager"]
        motion = next(item for item in rviz_scene["Displays"] if item["Name"] == "MotionPlanning")
        motion["Scene Robot"].update({
            "Robot Alpha": 1.0,
            "Show Robot Visual": True,
            "Show Robot Collision": False,
        })
        if not alignment:
            cad_views = yaml.safe_load(CHECKERBOARD_MODEL.with_suffix(".rviz").read_text())
            rviz_scene["Views"]["Saved"] = [
                view for view in cad_views["Visualization Manager"]["Views"]["Saved"]
                if view["Name"] in ("Checkerboard face", "G2 bridge side")
            ]
        rviz_path = work / "moveit.rviz"
        rviz_path.write_text(yaml.safe_dump(rviz_config, sort_keys=False))
        actions.append(Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", str(rviz_path)],
            parameters=[
                config.robot_description, config.robot_description_semantic,
                config.robot_description_kinematics, config.planning_pipelines, config.joint_limits,
            ],
            remappings=feedback_remap,
            output="screen",
        ))
    return actions


def driver_launch():
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(
            get_package_share_path("agx_arm_ctrl") / "launch" / "start_single_agx_arm.launch.py"
        )),
        launch_arguments={
            "arm_type": "nero",
            "can_port": LaunchConfiguration("can_port"),
            "effector_type": "none",
            "auto_enable": "false",
            "control_enabled": "false",
            "fast_mode": "false",
            "speed_percent": "10",
        }.items(),
    )


def camera_launch():
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(
            get_package_share_path("realsense2_camera") / "launch" / "rs_launch.py"
        )),
        launch_arguments={
            "camera_namespace": "nero_supply", "camera_name": "d435",
            "serial_no": LaunchConfiguration("camera_serial"), "enable_depth": "false",
        }.items(),
    )


def collector_action(context):
    workspace = Path(__file__).resolve().parents[3]
    session = LaunchConfiguration("session").perform(context)
    orientation = LaunchConfiguration("orientation_mode").perform(context)
    if not session or not all(c in "abcdefghijklmnopqrstuvwxyz0123456789_-" for c in session):
        raise ValueError("session must be a nonempty lower-case name")
    get_logger("nero_calibration").info(f"Calibration session: {workspace / 'calibration_runs' / session}")
    get_logger("nero_calibration").info(f"Calibration board orientation mode: {orientation}")
    return ExecuteProcess(
        cmd=[
            "docker", "run", "--rm", "--name", "box-nero-calibration-live", "--network", "host",
            "--user", f"{os.getuid()}:{os.getgid()}",
            "--mount", f"type=bind,source={workspace},target=/workspaces/ps_ws",
            "-w", "/workspaces/ps_ws", "--entrypoint", "/bin/bash",
            "-e", f"NERO_CALIBRATION_SESSION={session}",
            "-e", f"NERO_CALIBRATION_BOARD={orientation}",
            "-e", "ROS_DOMAIN_ID", "-e", "ROS_LOCALHOST_ONLY", "-e", "RMW_IMPLEMENTATION",
            "-e", "FASTRTPS_DEFAULT_PROFILES_FILE=/workspaces/ps_ws/src/nero_g2_calibration/scripts/fastdds_udp.xml",
            "-e", "ROS_LOG_DIR=/tmp/nero_calibration_logs",
            "cobot-humble:local", "-c",
            "source /opt/ros/humble/setup.bash && source install/local_setup.bash && "
            'exec ros2 launch nero_g2_calibration capture.launch.py session_dir:="$PWD/calibration_runs/$NERO_CALIBRATION_SESSION" '
            "image_topic:=/nero_supply/d435/color/image_raw "
            'camera_info_topic:=/nero_supply/d435/color/camera_info orientation_mode:="$NERO_CALIBRATION_BOARD"',
        ],
        output="screen",
    )


def start(context):
    mode = LaunchConfiguration("mode").perform(context)
    if mode in ("preview", "moveit"):
        return start_moveit(context)
    if mode == "driver":
        return [driver_launch()]
    if mode == "camera":
        return [camera_launch()]
    if mode == "collector":
        return [collector_action(context)]

    actions = [
        driver_launch(), camera_launch(), collector_action(context),
        TimerAction(period=1.0, actions=[OpaqueFunction(function=start_moveit)]),
    ]
    if LaunchConfiguration("use_rviz").perform(context) == "true":
        actions.append(TimerAction(period=2.0, actions=[ExecuteProcess(
            cmd=[sys.executable, str(Path(__file__).with_name("capture_viewer.py"))],
            output="screen",
        )]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "mode", default_value="preview",
            choices=["preview", "live", "driver", "camera", "moveit", "collector"],
        ),
        DeclareLaunchArgument("can_port", default_value="can0"),
        DeclareLaunchArgument("camera_serial", default_value="_SET_D435_SERIAL"),
        DeclareLaunchArgument("session", default_value=""),
        DeclareLaunchArgument("orientation_mode", default_value="marker", choices=["marker", "charuco"]),
        DeclareLaunchArgument("use_rviz", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("tool_model", default_value="checkerboard", choices=["checkerboard", "alignment"]),
        OpaqueFunction(function=start),
    ])
