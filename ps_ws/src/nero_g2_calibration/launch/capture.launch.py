from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = {
        "session_dir": None,
        "image_topic": "/camera/camera/color/image_raw",
        "camera_info_topic": "/camera/camera/color/camera_info",
        "base_frame": "base_link",
        "tool_frame": "link7",
        "orientation_mode": "marker",
    }
    declarations = [
        DeclareLaunchArgument(name, default_value=value) if value is not None
        else DeclareLaunchArgument(name, description="Path to a local calibration session directory")
        for name, value in args.items()
    ]
    return LaunchDescription([
        *declarations,
        Node(
            package="nero_g2_calibration",
            executable="capture",
            name="nero_g2_capture",
            parameters=[{name: LaunchConfiguration(name) for name in args}],
            output="screen",
        ),
    ])
