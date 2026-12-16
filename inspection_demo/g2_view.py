"""Display the mounted NERO–G2 model using simulated or measured joint states."""
import math
import tempfile
import time
from pathlib import Path
from xml.etree import ElementTree as ET

import rclpy
import yaml
from launch_ros.actions import Node as LaunchNode
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

from field_runtime import ARM, G2, JAWS, MAX_STROKE, launch_all, measured_positions
from grasp_model import ARM_JOINTS, VENDOR, build_model


NAMESPACE = "/nero_g2_view"
JOINT_TOPIC = NAMESPACE + "/joint_states"
DESCRIPTION = NAMESPACE + "/robot_description"
TF_REMAP = [("/tf", NAMESPACE + "/tf"), ("/tf_static", NAMESPACE + "/tf_static")]


class ViewJoints(Node):
    def __init__(self, live):
        super().__init__("nero_g2_view_joints")
        self.live, self.arm, self.gripper = live, None, None
        self.start = time.monotonic()
        self.output = self.create_publisher(JointState, JOINT_TOPIC, 10)
        if live:
            self.create_subscription(JointState, ARM, self.arm_state, qos_profile_sensor_data)
            self.create_subscription(JointState, G2, self.gripper_state, qos_profile_sensor_data)
        self.create_timer(.05, self.publish_joints)

    def arm_state(self, msg):
        self.arm = msg

    def gripper_state(self, msg):
        self.gripper = msg

    def publish_joints(self):
        if self.live:
            try:
                arm, stroke = measured_positions(self, self.arm, self.gripper)
            except ValueError as error:
                self.get_logger().warning(str(error), throttle_duration_sec=3.)
                return
            positions = arm.tolist()
            stamp = min((self.arm.header.stamp, self.gripper.header.stamp), key=lambda t: (t.sec, t.nanosec))
        else:
            positions = [0., .36, -.2, .52, 0., -.6, 0.]
            phase = 2*math.pi*(time.monotonic()-self.start)/8.
            stroke = .040-.030*math.cos(phase)
            stamp = self.get_clock().now().to_msg()
        msg = JointState()
        msg.header.stamp = stamp
        msg.name, msg.position = list(ARM_JOINTS + JAWS), [*positions, stroke/2, stroke/2]
        self.output.publish(msg)


def run_feedback(live):
    rclpy.init(args=[])
    node = ViewJoints(live)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def launch_view(live, *, drivers=()):
    from launch.actions import ExecuteProcess
    import sys

    with tempfile.TemporaryDirectory(prefix="nero-g2-view-") as scratch:
        stage = Path(scratch)
        description = ET.tostring(build_model(jaw_travel=MAX_STROKE/2), encoding="unicode")
        rviz = yaml.safe_load((VENDOR / "rviz/display.rviz").read_text())
        manager = rviz["Visualization Manager"]
        manager["Displays"] = [display for display in manager["Displays"]
                               if display["Class"] != "rviz_default_plugins/TF"]
        model = next(d for d in manager["Displays"] if d["Class"] == "rviz_default_plugins/RobotModel")
        model["Description Topic"].update(Value=DESCRIPTION, **{"Durability Policy": "Transient Local"})
        model["Name"] = "NERO + G2 · Live feedback" if live else "NERO + G2 · Simulated opening"
        current = manager["Views"]["Current"]
        current.update({"Target Frame": "nero_g2_body", "Distance": .65, "Pitch": .3, "Yaw": 1.0})
        current["Focal Point"] = {"X": 0., "Y": 0., "Z": .05}
        rviz_path = stage / ("NERO G2 live.rviz" if live else "NERO G2 mock.rviz")
        rviz_path.write_text(yaml.safe_dump(rviz, sort_keys=False))

        field = Path(__file__).with_name("field_runtime.py")
        feedback = ExecuteProcess(cmd=[sys.executable, str(field), "_g2-view-joints",
                                       *(["--live"] if live else [])], output="screen")
        publisher = LaunchNode(package="robot_state_publisher", executable="robot_state_publisher",
                               name="nero_g2_view_state", parameters=[{"robot_description": description}],
                               remappings=[("joint_states", JOINT_TOPIC), ("robot_description", DESCRIPTION),
                                           *TF_REMAP], output="screen")
        view = LaunchNode(package="rviz2", executable="rviz2", name="nero_g2_view_rviz",
                          arguments=["-d", str(rviz_path)], remappings=TF_REMAP, output="screen")
        processes = [*drivers, feedback, publisher, view]
        return launch_all(processes, processes)
