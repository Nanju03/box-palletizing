"""Capture stationary checkerboard observations with the robot pose at image time."""

from collections import OrderedDict
import json
import math
import os
from pathlib import Path
from tempfile import TemporaryDirectory

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .charuco import charuco_corners


NANOSECONDS = 1_000_000_000
HISTORY_SIZE = 30

# Coordinates of the printed L relative to its nearest inner corner, in square pitches.
_MARKER_STROKE = np.linspace(-1.31, -1.19, 9)
_MARKER_DARK = np.concatenate((
    np.column_stack((_MARKER_STROKE, np.full(9, -1.31))),
    np.column_stack((np.full(9, -1.31), _MARKER_STROKE)),
))
_MARKER_LIGHT = np.array([[-1.25, -1.25], [-1.25, -1.20], [-1.20, -1.25], [-1.20, -1.20]])
_MARKER_PROBES = np.vstack((_MARKER_DARK, _MARKER_LIGHT))
_MIN_MARKER_CONTRAST = 24.0
_MIN_MARKER_SEPARATION = 18.0


def stamp_ns(stamp):
    return stamp.sec * NANOSECONDS + stamp.nanosec


def image_to_bgr(msg):
    """Decode common 8-bit ROS image encodings, respecting padded rows."""
    encoding = msg.encoding.lower()
    conversions = {
        "bgr8": (3, None),
        "rgb8": (3, cv2.COLOR_RGB2BGR),
        "bgra8": (4, cv2.COLOR_BGRA2BGR),
        "rgba8": (4, cv2.COLOR_RGBA2BGR),
        "mono8": (1, cv2.COLOR_GRAY2BGR),
        "8uc1": (1, cv2.COLOR_GRAY2BGR),
    }
    if encoding not in conversions:
        raise ValueError(f"unsupported image encoding {msg.encoding!r}; use an 8-bit RGB image")
    channels, conversion = conversions[encoding]
    row_width = msg.width * channels
    if not msg.width or not msg.height or msg.step < row_width:
        raise ValueError("invalid image dimensions or stride")
    source = np.frombuffer(msg.data, dtype=np.uint8)
    if source.size != msg.height * msg.step:
        raise ValueError("image data length does not match height and step")
    packed = source.reshape(msg.height, msg.step)[:, :row_width]
    if channels > 1:
        packed = packed.reshape(msg.height, msg.width, channels)
    return np.ascontiguousarray(packed) if conversion is None else cv2.cvtColor(packed, conversion)


def camera_model(info, image, rectified):
    """Use raw K/D, or the left 3x3 of P for a rectified image."""
    if (info.width, info.height) != (image.width, image.height):
        raise ValueError("image and CameraInfo resolutions differ")
    if rectified:
        projection = np.asarray(info.p, dtype=float).reshape(3, 4)
        rectification = np.asarray(info.r, dtype=float).reshape(3, 3)
        if not np.allclose(rectification, np.eye(3), atol=1e-6) or not np.allclose(projection[:, 3], 0):
            raise ValueError("Use raw color for a CameraInfo with stereo offset or nonidentity rectification")
        intrinsics = projection[:, :3].copy()
        distortion = np.zeros(5)
    else:
        intrinsics = np.asarray(info.k, dtype=float).reshape(3, 3)
        distortion = np.asarray(info.d, dtype=float)
        if info.distortion_model not in ("", "plumb_bob", "rational_polynomial"):
            raise ValueError(f"unsupported distortion model {info.distortion_model!r}; use a rectified image")
        if not distortion.size:
            distortion = np.zeros(5)
        if distortion.size not in (4, 5, 8, 12, 14):
            raise ValueError("CameraInfo has an unsupported distortion coefficient count")
    if (
        not np.isfinite(intrinsics).all() or not np.isfinite(distortion).all()
        or intrinsics[0, 0] <= 0 or intrinsics[1, 1] <= 0
        or not np.allclose(intrinsics[2], (0, 0, 1), atol=1e-6)
    ):
        raise ValueError("CameraInfo is missing a valid intrinsic calibration")
    return intrinsics, distortion


def grid_points(columns, rows, pitch):
    x, y = np.meshgrid(np.arange(columns), np.arange(rows))
    xy = np.column_stack((x.ravel(), y.ravel())).astype(np.float64) * pitch
    return np.column_stack((xy, np.zeros(xy.shape[0])))


def fit_board(points, corners, intrinsics, distortion):
    ok, rotation, translation = cv2.solvePnP(
        points, corners, intrinsics, distortion, flags=cv2.SOLVEPNP_ITERATIVE,
    )
    if not ok or not np.isfinite(rotation).all() or not np.isfinite(translation).all():
        raise ValueError("checkerboard pose could not be solved")
    rotation_matrix = cv2.Rodrigues(rotation)[0]
    if np.any((points @ rotation_matrix.T + translation.reshape(3))[:, 2] <= 0):
        raise ValueError("checkerboard pose places points behind the camera")
    projected, _ = cv2.projectPoints(points, rotation, translation, intrinsics, distortion)
    residual = projected.reshape(-1, 2) - corners.reshape(-1, 2)
    rmse = float(np.sqrt(np.mean(np.sum(residual ** 2, axis=1))))
    return rotation, translation, rmse


def marker_scores(gray, columns, rows, pitch, rotation, translation, intrinsics, distortion):
    """Compare contrast at the two possible L locations on the existing PDF."""
    probes = np.vstack((_MARKER_PROBES, np.array([columns - 1, rows - 1]) - _MARKER_PROBES))
    points = np.column_stack((probes * pitch, np.zeros(len(probes))))
    projected, _ = cv2.projectPoints(points, rotation, translation, intrinsics, distortion)
    pixels = projected.reshape(2, len(_MARKER_PROBES), 2).astype(np.float32)
    if (
        np.any(pixels[..., 0] < 1) or np.any(pixels[..., 0] >= gray.shape[1] - 1)
        or np.any(pixels[..., 1] < 1) or np.any(pixels[..., 1] >= gray.shape[0] - 1)
    ):
        raise ValueError("keep the entire printed board and its corner mark inside the image")
    values = cv2.remap(gray, pixels[..., 0].copy(), pixels[..., 1].copy(), cv2.INTER_LINEAR)
    dark_count = len(_MARKER_DARK)
    return values[:, dark_count:].mean(axis=1) - values[:, :dark_count].mean(axis=1)


def observe_board(image, columns, rows, pitch, orientation_mode, intrinsics, distortion):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    if orientation_mode == "charuco":
        points, corners = charuco_corners(gray, columns, rows, pitch, intrinsics, distortion)
        return fit_board(points, corners, intrinsics, distortion)
    found, corners = cv2.findChessboardCornersSB(gray, (columns, rows), cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not found:
        raise ValueError(f"checkerboard with {columns} × {rows} inner corners not detected")
    points = grid_points(columns, rows, pitch)
    if orientation_mode == "flipped":
        corners = np.ascontiguousarray(corners[::-1])
    pose = fit_board(points, corners, intrinsics, distortion)
    if orientation_mode == "marker":
        scores = marker_scores(
            gray, columns, rows, pitch, pose[0], pose[1], intrinsics, distortion,
        )
        if max(scores) < _MIN_MARKER_CONTRAST or abs(scores[0] - scores[1]) < _MIN_MARKER_SEPARATION:
            raise ValueError("printed L corner is ambiguous; improve lighting or move the board closer")
        if scores[1] > scores[0]:
            pose = fit_board(points, np.ascontiguousarray(corners[::-1]), intrinsics, distortion)
    return pose


def pose_values(translation, quaternion):
    p = np.asarray(translation, dtype=float).reshape(3)
    q = np.asarray(quaternion, dtype=float).reshape(4)
    norm = np.linalg.norm(q)
    if not np.isfinite(p).all() or not np.isfinite(q).all() or norm < 1e-12:
        raise ValueError("invalid transform position or rotation")
    return {"translation": p.tolist(), "quaternion_xyzw": (q / norm).tolist()}


def pnp_pose_values(rotation, translation):
    vector = rotation.reshape(3)
    angle = np.linalg.norm(vector)
    xyz = vector * (math.sin(angle / 2) / angle if angle else 0.5)
    return pose_values(translation, (*xyz, math.cos(angle / 2)))


def save_sample(directory, stamp, data, image):
    stem = f"{stamp:020d}"
    metadata = directory / f"{stem}.json"
    photo = directory / f"{stem}.png"
    if metadata.exists() or photo.exists():
        raise ValueError("this image timestamp has already been saved; wait for a fresh frame")

    encoded, png = cv2.imencode(".png", image)
    if not encoded:
        raise OSError("could not encode image as PNG")
    data["image_file"] = photo.name
    # The JSON file is the completion marker. A reader sees either a complete record or no sample.
    with TemporaryDirectory(dir=directory) as temporary:
        staged_photo = Path(temporary) / photo.name
        staged_metadata = Path(temporary) / metadata.name
        staged_photo.write_bytes(png.tobytes())
        staged_metadata.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        os.link(staged_photo, photo)
        try:
            os.link(staged_metadata, metadata)
        except OSError:
            photo.unlink()
            raise
    return metadata


def check_session_board(directory, orientation_mode):
    charuco = orientation_mode == "charuco"
    for path in sorted(directory.glob("*.json")):
        try:
            record = json.loads(path.read_text(encoding="utf-8"))
            if not isinstance(record, dict):
                raise ValueError("expected a sample object")
        except (OSError, ValueError) as error:
            raise ValueError(f"could not check the board mode of {path.name}: {error}") from error
        if (record.get("orientation_mode") == "charuco") != charuco:
            raise ValueError(f"{path.name} uses a different board type; start a new calibration session")


class CaptureNode(Node):
    def __init__(self):
        super().__init__("nero_g2_capture")
        defaults = {
            "session_dir": "~/nero_g2_calibration",
            "image_topic": "/camera/camera/color/image_raw",
            "camera_info_topic": "/camera/camera/color/camera_info",
            "base_frame": "base_link",
            "tool_frame": "link7",
            "board_columns": 7,
            "board_rows": 5,
            "square_size_m": 0.025,
            "orientation_mode": "marker",
            "rectified": False,
            "max_image_age_s": 2.0,
            "camera_info_tolerance_s": 0.0,
            "max_reprojection_rmse_px": 1.0,
        }
        self.declare_parameters("", list(defaults.items()))
        options = {key: self.get_parameter(key).value for key in defaults}
        self.base_frame, self.tool_frame = options["base_frame"], options["tool_frame"]
        if not self.base_frame or not self.tool_frame or self.base_frame == self.tool_frame:
            raise ValueError("set two distinct TF names for base_frame and tool_frame")
        self.columns, self.rows, self.pitch = (options[k] for k in ("board_columns", "board_rows", "square_size_m"))
        self.orientation_mode = options["orientation_mode"]
        if self.columns < 3 or self.rows < 3 or not math.isfinite(self.pitch) or self.pitch <= 0:
            raise ValueError("set 3 or more inner corners on each axis and a positive square_size_m")
        if self.orientation_mode not in ("marker", "detected", "flipped", "charuco"):
            raise ValueError("orientation_mode must be marker, detected, flipped or charuco")
        if self.orientation_mode == "charuco":
            if not hasattr(getattr(cv2, "aruco", None), "CharucoBoard_create"):
                raise ValueError("ChArUco mode requires the Humble OpenCV ArUco module")
            if (self.columns + 1) * (self.rows + 1) > 101:
                raise ValueError("ChArUco marker count exceeds the DICT_4X4_50 dictionary")
        self.rectified = options["rectified"]
        self.max_age = options["max_image_age_s"]
        self.info_tolerance = options["camera_info_tolerance_s"]
        self.max_rmse = options["max_reprojection_rmse_px"]
        if not all(math.isfinite(v) for v in (self.max_age, self.info_tolerance, self.max_rmse)):
            raise ValueError("capture thresholds must be finite")
        if self.max_age <= 0 or self.max_rmse <= 0 or self.info_tolerance < 0:
            raise ValueError("set positive image age and RMSE limits and nonnegative CameraInfo tolerance")

        self.samples = Path(options["session_dir"]).expanduser() / "samples"
        self.samples.mkdir(parents=True, exist_ok=True)
        check_session_board(self.samples, self.orientation_mode)
        self.images = OrderedDict()
        self.camera_infos = OrderedDict()
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(Image, options["image_topic"], self.cache_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, options["camera_info_topic"], self.cache_info, qos_profile_sensor_data)
        self.create_service(Trigger, "~/capture", self.capture_training)
        self.create_service(Trigger, "~/capture_validation", self.capture_validation)
        self.get_logger().info(
            f"Ready to capture {self.columns}×{self.rows} inner corners "
            f"({self.orientation_mode}) into {self.samples}; "
            f"looking up {self.base_frame} <- {self.tool_frame} at image time"
        )

    def cache_image(self, message):
        self.add_message(self.images, message)

    def cache_info(self, message):
        self.add_message(self.camera_infos, message)

    @staticmethod
    def add_message(cache, message):
        key = stamp_ns(message.header.stamp), message.header.frame_id
        cache[key] = message
        cache.move_to_end(key)
        if len(cache) > HISTORY_SIZE:
            cache.popitem(last=False)

    def matching_info(self, stamp, optical_frame):
        info = self.camera_infos.get((stamp, optical_frame))
        if info is not None or not self.info_tolerance:
            return info
        limit = self.info_tolerance * NANOSECONDS
        matches = (
            (abs(time - stamp), msg) for (time, frame), msg in self.camera_infos.items()
            if time > 0 and frame == optical_frame and abs(time - stamp) <= limit
        )
        closest = min(matches, key=lambda item: item[0], default=None)
        return closest[1] if closest else None

    def synchronized_sample(self):
        if not self.images:
            raise ValueError("no RGB image received")
        now = self.get_clock().now().nanoseconds
        info_matched = False
        attempted_tf = False
        last_tf_error = None
        for (stamp, frame), image in sorted(self.images.items(), reverse=True):
            if stamp <= 0 or not frame:
                continue
            age = (now - stamp) / NANOSECONDS
            if age < -0.05 or age > self.max_age:
                continue
            info = self.matching_info(stamp, frame)
            if info is None:
                continue
            info_matched = True
            if (self.samples / f"{stamp:020d}.json").exists():
                continue
            attempted_tf = True
            try:
                transform = self.buffer.lookup_transform(
                    self.base_frame, self.tool_frame,
                    Time.from_msg(image.header.stamp, clock_type=self.get_clock().clock_type),
                )
            except TransformException as error:
                last_tf_error = error
                continue
            return stamp, frame, image, info, transform.transform
        if attempted_tf:
            raise ValueError(f"base-to-tool TF unavailable at a fresh image timestamp: {last_tf_error}")
        if info_matched:
            raise ValueError("all fresh frames were already captured; wait for new frames")
        raise ValueError("no fresh RGB image with a timestamp- and frame-matched CameraInfo; check topics and clocks")

    def capture_training(self, request, response):
        return self.capture(response, holdout=False)

    def capture_validation(self, request, response):
        return self.capture(response, holdout=True)

    def capture(self, response, holdout):
        try:
            stamp, frame, image, info, transform = self.synchronized_sample()
            pixels = image_to_bgr(image)
            intrinsics, distortion = camera_model(info, image, self.rectified)
            rotation, translation, rmse = observe_board(
                pixels, self.columns, self.rows, self.pitch, self.orientation_mode, intrinsics, distortion,
            )
            if rmse > self.max_rmse:
                raise ValueError(f"reprojection RMSE {rmse:.3f} px exceeds {self.max_rmse:.3f} px")
            t = transform.translation
            q = transform.rotation
            data = {
                "schema_version": 1,
                "base_frame": self.base_frame,
                "tool_frame": self.tool_frame,
                "optical_frame": frame,
                "base_to_tool": pose_values((t.x, t.y, t.z), (q.x, q.y, q.z, q.w)),
                "optical_to_board": pnp_pose_values(rotation, translation),
                "holdout": holdout,
                "image_stamp_ns": stamp,
                "camera_info_stamp_ns": stamp_ns(info.header.stamp),
                "board_columns": self.columns,
                "board_rows": self.rows,
                "square_size_m": self.pitch,
                "reprojection_rmse_px": rmse,
                "orientation_mode": self.orientation_mode,
                "rectified": self.rectified,
                "camera_matrix": intrinsics.tolist(),
                "distortion_coefficients": distortion.tolist(),
            }
            metadata = save_sample(self.samples, stamp, data, pixels)
        except (ValueError, OSError, cv2.error) as error:
            response.success = False
            response.message = str(error)
            self.get_logger().warning(response.message)
            return response
        response.success = True
        response.message = f"Saved {'validation' if holdout else 'training'} sample {metadata.name} ({rmse:.3f} px)"
        self.get_logger().info(response.message)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CaptureNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
