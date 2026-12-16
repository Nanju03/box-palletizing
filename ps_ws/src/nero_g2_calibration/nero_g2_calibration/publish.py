"""Attach the camera driver's TF tree to the NERO base using a saved calibration."""

import json
from math import isfinite
from pathlib import Path
import time

from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformException, TransformListener
import yaml

from .solve import encode_transform, inverse_transform, parse_transform


def frame_name(value):
    if not isinstance(value, str) or not value or value.startswith("/") or any(c.isspace() for c in value):
        raise ValueError("Use a non-empty TF frame name without spaces or an initial slash")
    return value


class CalibrationPublisher(Node):
    def __init__(self):
        super().__init__("nero_g2_calibrated_tf")
        self.declare_parameter("calibration_file", "")
        self.declare_parameter("camera_link_frame", "camera_link")
        self.declare_parameter("tf_wait_seconds", 5.0)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.broadcaster = StaticTransformBroadcaster(self)

    def start(self):
        filename = self.get_parameter("calibration_file").value
        if not filename:
            raise ValueError("Set calibration_file to the complete path of calibration.json")
        data = json.loads(Path(filename).expanduser().read_text(encoding="utf-8"))
        if not isinstance(data, dict) or data.get("schema_version") != 1:
            raise ValueError("Expected calibration schema 1")
        base = frame_name(data.get("base_frame"))
        optical = frame_name(data.get("optical_frame"))
        root = frame_name(self.get_parameter("camera_link_frame").value)
        if base in (root, optical):
            raise ValueError("Camera frames must differ from the robot base frame")
        base_optical = parse_transform(data["base_to_optical"])

        wait_seconds = self.get_parameter("tf_wait_seconds").value
        if not isfinite(wait_seconds) or wait_seconds <= 0:
            raise ValueError("tf_wait_seconds must be positive")
        # Listen before attaching so replayed /tf_static parent edges can be checked too.
        deadline = time.monotonic() + wait_seconds
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=max(0.0, min(0.1, deadline - time.monotonic())))
        if not rclpy.ok():
            return
        graph = yaml.safe_load(self.buffer.all_frames_as_yaml()) or {}
        if root in graph and graph[root].get("parent"):
            raise ValueError(f"{root} already has parent {graph[root]['parent']}; choose the camera TF root")
        if self.buffer.can_transform(root, base, Time()):
            raise ValueError(f"{base} is already in the camera tree; adding {base} -> {root} would form a loop")
        if root == optical:
            base_root = base_optical
        else:
            if not self.buffer.can_transform(root, optical, Time()):
                raise ValueError(f"Missing camera-driver TF {root} <- {optical}")
            tf = self.buffer.lookup_transform(root, optical, Time()).transform
            t, q = tf.translation, tf.rotation
            root_optical = parse_transform({
                "translation": (t.x, t.y, t.z),
                "quaternion_xyzw": (q.x, q.y, q.z, q.w),
            })
            base_root = base_optical @ inverse_transform(root_optical)

        encoded = encode_transform(base_root)
        message = TransformStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = base
        message.child_frame_id = root
        t = message.transform.translation
        q = message.transform.rotation
        t.x, t.y, t.z = encoded["translation"]
        q.x, q.y, q.z, q.w = encoded["quaternion_xyzw"]
        self.broadcaster.sendTransform(message)
        self.get_logger().info(f"Published static TF {base} -> {root} from {filename}")


def main():
    rclpy.init()
    node = CalibrationPublisher()
    try:
        node.start()
        if rclpy.ok():
            rclpy.spin(node)
    except (OSError, KeyError, TypeError, ValueError, TransformException) as exc:
        node.get_logger().error(str(exc))
        return 1
    except (KeyboardInterrupt, ExternalShutdownException):
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0
