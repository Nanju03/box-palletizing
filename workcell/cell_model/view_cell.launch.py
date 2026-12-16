"""Display the static cell or play a local, planning-only MoveIt demonstration."""

import math
import sys
from pathlib import Path
from xml.etree import ElementTree as ET

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
NAMESPACE = "palletizing_preview"
# Swing the parked hand clear of the carousel overview camera.
PANDA_READY = (-math.pi / 4, -math.pi / 4, 0.0, -3 * math.pi / 4, 0.0, math.pi / 2, math.pi / 4)
INDEX_ANGLES = (0.0, -2 * math.pi / 3, 2 * math.pi / 3)
NERO_CHECKERBOARD_POSE = (0.9556, 1.4127, 1.8180, 1.6435, -1.1782, -0.4664, -1.2880)


def start_view(context):
    demo = IfCondition(LaunchConfiguration("demo")).evaluate(context)
    scene = LaunchConfiguration("scene").perform(context)
    checkerboard = scene == "checkerboard"
    namespace = "g2_checkerboard_preview" if checkerboard else NAMESPACE
    mission = LaunchConfiguration("mission").perform(context)
    index = int(LaunchConfiguration("index").perform(context))
    scan_deg = float(LaunchConfiguration("scan_deg").perform(context))
    if not math.isfinite(scan_deg):
        raise ValueError("scan_deg must be finite")
    # Initially slot 2 is at inspection. After an advance, slot 1 is there.
    slot_at_scan = (2, 1, 3)[index]
    tip = LaunchConfiguration("panda_tip_mm").perform(context)
    layout = LaunchConfiguration("buffer_layout").perform(context)
    if scene != "design":
        if demo or mission != "four" or tip or layout != "standard8":
            raise ValueError(f"scene:={scene} displays a fixed configuration of the surveyed cell")
        preview = ROOT / "g2_checkerboard/checkerboard_preview" if checkerboard else ROOT / "photo_cell"
        description_file = preview.with_suffix(".urdf")
        description = description_file.read_text(encoding="utf-8")
        rviz_config = preview.with_suffix(".rviz")
    else:
        from build_cell import load_cell

        description_file = ROOT / "palletizing_cell.urdf"
        description = ET.tostring(
            load_cell(float(tip) if tip else None, layout).getroot(), encoding="unicode"
        )
        rviz_config = ROOT / "palletizing_cell.rviz"
    zeros = {f"panda_joint{number}": value for number, value in enumerate(PANDA_READY, 1)}
    if scene != "design":
        # Approximate parked poses from the photos, for the local joint-state publisher.
        zeros.update(panda_joint1=0.10, panda_joint2=-0.75, panda_joint4=-2.05, panda_joint6=1.40)
    if checkerboard:
        # A single virtual viewing pose with the target facing the supply camera.
        zeros.update({f"nero_joint{i}": angle for i, angle in enumerate(NERO_CHECKERBOARD_POSE, 1)})
    else:
        zeros["nero_g2_finger_1_joint"] = 0.034
        if scene == "photo":
            zeros.update(nero_joint1=2.45, nero_joint2=-0.44, nero_joint4=2.05,
                         nero_joint5=1.50, nero_joint6=0.60)
    zeros.update(
        panda_finger_joint1=0.027,
        turntable_index_joint=INDEX_ANGLES[index],
    )
    zeros[f"inspection_slot_{slot_at_scan}_spin_joint"] = math.remainder(math.radians(scan_deg), math.tau)
    sliders = LaunchConfiguration("sliders")
    publisher_options = {
        "namespace": namespace,
        "arguments": [str(description_file)],
        "parameters": [{"zeros": zeros}],
        "output": "screen",
    }
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        namespace=namespace,
        name="cell_rviz",
        arguments=["-d", str(rviz_config)],
        condition=IfCondition(LaunchConfiguration("rviz")),
        output="screen",
    )
    if demo or mission != "four":
        from demo_moveit import demo_description, planning_parameters

        description = demo_description(description)
        # Jazzy 2.12.4 frees service callbacks after unloading their capability library on shutdown.
        # Keep just that library loaded for the lifetime of the local move_group process.
        preload = "libmoveit_move_group_default_capabilities.so"
        if previous := context.environment.get("LD_PRELOAD"):
            preload += " " + previous
        player = ExecuteProcess(
            cmd=[
                sys.executable,
                str(ROOT / "cell_demo.py"),
                *(["--panda-tip-mm", tip] if tip else []),
                "--buffer-layout",
                layout,
                "--pallets",
                LaunchConfiguration("pallets"),
                "--mission",
                mission,
                "--labels",
                LaunchConfiguration("labels"),
                "--seed",
                LaunchConfiguration("seed"),
                "--speed",
                LaunchConfiguration("speed"),
                "--loop",
                LaunchConfiguration("loop"),
            ],
            output="screen",
        )
        publishers = [
            Node(
                condition=IfCondition("true" if mission == "four" else "false"),
                package="moveit_ros_move_group",
                executable="move_group",
                namespace=NAMESPACE,
                parameters=[planning_parameters(description)],
                additional_env={"LD_PRELOAD": preload},
                output="screen",
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=player, on_exit=[EmitEvent(event=Shutdown(reason="Demo player exited"))]
                )
            ),
            player,
        ]
    else:
        publishers = [
            Node(
                package="joint_state_publisher_gui",
                executable="joint_state_publisher_gui",
                condition=IfCondition(sliders),
                **publisher_options,
            ),
            Node(
                package="joint_state_publisher",
                executable="joint_state_publisher",
                condition=UnlessCondition(sliders),
                **publisher_options,
            ),
        ]
    return [
        SetEnvironmentVariable("ROS_DOMAIN_ID", "84" if checkerboard else "83"),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            namespace=namespace,
            parameters=[{"robot_description": description}],
            output="screen",
        ),
        *publishers,
        RegisterEventHandler(
            OnProcessExit(
                target_action=rviz,
                on_exit=[EmitEvent(event=Shutdown(reason="RViz closed"))],
            )
        ),
        rviz,
    ]


def generate_launch_description():
    from build_cell import BUFFER_LAYOUTS

    return LaunchDescription(
        [
            SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST"),
            SetEnvironmentVariable("ROS_STATIC_PEERS", ""),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument("scene", default_value="design", choices=["design", "photo", "checkerboard"]),
            DeclareLaunchArgument("demo", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument(
                "mission",
                default_value="four",
                choices=["four", "base", "challenge"],
                description="Four-parcel MoveIt demo or full-batch placement geometry.",
            ),
            DeclareLaunchArgument(
                "labels", default_value="auto", choices=["auto", "random", "practice", "heavy", "fragile"]
            ),
            DeclareLaunchArgument(
                "panda_tip_mm",
                default_value="",
                description="Panda tip length from mount in mm; 0 selects stock, omitted uses the saved model.",
            ),
            DeclareLaunchArgument(
                "buffer_layout", default_value="standard8", choices=BUFFER_LAYOUTS
            ),
            DeclareLaunchArgument("pallets", default_value="1", choices=["1", "2"]),
            DeclareLaunchArgument("seed", default_value="7"),
            DeclareLaunchArgument("speed", default_value="1.0"),
            DeclareLaunchArgument("loop", default_value="true", choices=["true", "false"]),
            DeclareLaunchArgument("sliders", default_value="true"),
            DeclareLaunchArgument("index", default_value="0", choices=["0", "1", "2"]),
            DeclareLaunchArgument(
                "scan_deg",
                default_value="0.0",
                description="Initial local angle of the slot at inspection, in degrees",
            ),
            OpaqueFunction(function=start_view),
        ]
    )
