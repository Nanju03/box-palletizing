"""Detect one B1 and measure its top face against the supply surface in Humble."""

import math
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion, Vector3
from message_filters import ApproximateTimeSynchronizer, Subscriber
from parcel_interfaces.srv import MeasureBox
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener


class Detector:
    def __init__(self, model):
        self.net = cv2.dnn.readNetFromONNX(str(model))
        self.outputs = self.net.getUnconnectedOutLayersNames()
        anchors, strides = [], []
        for stride in (8, 16, 32):
            grid = np.arange(320 // stride, dtype=np.float32) + .5
            xx, yy = np.meshgrid(grid, grid)
            anchors.append(np.column_stack([xx.ravel(), yy.ravel()]))
            strides.extend([stride] * xx.size)
        self.anchors = np.vstack(anchors)
        self.strides = np.asarray(strides)[:, None]

    def boxes(self, bgr):
        h, w = bgr.shape[:2]
        scale = min(320 / w, 320 / h)
        rw, rh = round(w * scale), round(h * scale)
        x, y = (320 - rw) // 2, (320 - rh) // 2
        square = np.full((320, 320, 3), 114, dtype=np.uint8)
        square[y:y+rh, x:x+rw] = cv2.resize(bgr, (rw, rh))
        self.net.setInput(cv2.dnn.blobFromImage(square, 1 / 255., swapRB=True))
        heads = self.net.forward(self.outputs)
        dist = next(t[0].T for t in heads if t.shape[1] == 4)
        scores = next(t.ravel() for t in heads if t.shape[1] == 1)
        eligible = np.flatnonzero(scores >= .50)
        boxes = np.column_stack(((self.anchors - dist[:, :2]) * self.strides,
                                 (self.anchors + dist[:, 2:]) * self.strides))[eligible]
        rects = boxes.copy()
        rects[:, 2:] -= rects[:, :2]
        keep = np.asarray(cv2.dnn.NMSBoxes(rects.tolist(), scores[eligible].tolist(), .49, .45),
                          dtype=int).ravel()
        for idx in keep:
            xyxy = (boxes[idx] - [x, y, x, y]) / scale
            yield np.clip(xyxy, [0, 0, 0, 0], [w, h, w, h]), float(scores[eligible[idx]])


def transform_matrix(stamped):
    t, q = stamped.transform.translation, stamped.transform.rotation
    mat = np.eye(4)
    mat[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    mat[:3, 3] = [t.x, t.y, t.z]
    return mat


def measure_depth(depth_m, roi, intrinsics, distortion, camera_to_surface,
                  surface_size=(.380, .500)):
    x0, y0, x1, y1 = roi
    w, h = x1 - x0, y1 - y0
    if min(w, h) < 7:
        raise ValueError('Detection has too few depth pixels')
    left, top = max(0, int(x0 - .45*w)), max(0, int(y0 - .45*h))
    right = min(depth_m.shape[1], math.ceil(x1 + .45*w))
    bottom = min(depth_m.shape[0], math.ceil(y1 + .45*h))
    v, u = np.mgrid[top:bottom, left:right]
    depth = depth_m[v, u]
    ok = np.isfinite(depth) & (depth > .08) & (depth < 2.5)
    u, v, depth = u[ok], v[ok], depth[ok]
    if len(depth) < 60:
        raise ValueError('Insufficient valid depth')
    rays = cv2.undistortPoints(np.column_stack((u, v)).astype(float)[:, None, :],
                               intrinsics, distortion).reshape(-1, 2)
    points = np.column_stack((rays * depth[:, None], depth))
    points = points @ camera_to_surface[:3, :3].T + camera_to_surface[:3, 3]
    inside = (u >= x0-.12*w) & (u <= x1+.12*w) & (v >= y0-.12*h) & (v <= y1+.12*h)
    on_board = (np.abs(points[:, 0]) < surface_size[0] / 2) & (np.abs(points[:, 1]) < surface_size[1] / 2)
    surface = points[~inside & on_board, 2]
    if len(surface) < 30:
        raise ValueError('Supply surface not visible around B1')
    floor = np.median(surface)
    if abs(floor) > .012 or np.median(abs(surface - floor)) > .004:
        raise ValueError('Measured support surface disagrees with supply TF')
    upper = points[inside & on_board & (points[:, 2] > floor + .018)]
    if len(upper) < 30:
        raise ValueError('Insufficient raised surface inside detection')
    z = np.percentile(upper[:, 2], 65)
    upper = upper[abs(upper[:, 2] - z) <= .0035]
    if len(upper) < 30:
        raise ValueError('Unstable top surface')
    rect = cv2.minAreaRect(upper[:, :2].astype('float32'))
    corners = cv2.boxPoints(rect)
    edges = np.roll(corners, -1, axis=0) - corners
    lengths = np.linalg.norm(edges, axis=1)
    long_axis = edges[np.argmax(lengths)]
    size = np.array([max(lengths), min(lengths), z - floor])
    if np.any(abs(size - [.070, .045, .040]) > [.013, .010, .009]):
        raise ValueError(f'Depth dimensions inconsistent with B1: {np.round(size * 1000, 1)} mm')
    angle = math.atan2(long_axis[1], long_axis[0]) % math.pi
    return np.r_[rect[0], z], angle, size


class BoxCamera(Node):
    def __init__(self, *, surface_size=(.380, .500)):
        super().__init__('measure_b1')
        self.surface_size = surface_size
        self.detector = Detector(Path(__file__).with_name('b1_head.onnx'))
        self.bridge = CvBridge()
        self.overlay = self.create_publisher(Image, '/inspection/b1_measurement_image',
                                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self)
        self.plane = self.declare_parameter('surface_frame', 'supply_surface').value
        self.base = self.declare_parameter('base_frame', 'base_link').value
        prefix = self.declare_parameter('camera_prefix', '/nero_supply/d435').value.rstrip('/')
        self.frames = None
        self.arrived = 0.
        signals = [Subscriber(self, msg, prefix + topic, qos_profile=qos_profile_sensor_data)
                   for msg, topic in ((Image, '/color/image_raw'),
                                      (Image, '/aligned_depth_to_color/image_raw'),
                                      (CameraInfo, '/color/camera_info'))]
        self.sync = ApproximateTimeSynchronizer(signals, 8, .05)
        self.sync.registerCallback(self.on_images)
        self.create_service(MeasureBox, '/inspection/measure_b1', self.measure)

    def on_images(self, rgb, depth, info):
        self.frames = (rgb, depth, info)
        self.arrived = time.monotonic()

    def publish_overlay(self, rgb, info, image, top, yaw, size, to_plane):
        short_axis = np.array([-math.sin(yaw), math.cos(yaw), 0.])
        ends = np.stack([top, top-short_axis*size[1]/2, top+short_axis*size[1]/2])
        camera = (ends-to_plane[:3, 3]) @ to_plane[:3, :3]
        pixels, _ = cv2.projectPoints(camera, np.zeros(3), np.zeros(3),
                                      np.array(info.k).reshape(3, 3), np.array(info.d))
        center, a, b = map(tuple, pixels.reshape(3, 2).round().astype(int))
        overlay = image.copy()
        cv2.line(overlay, a, b, (255, 200, 20), 2)
        cv2.circle(overlay, center, 4, (40, 255, 20), -1)
        cv2.putText(overlay, f'B1  H={size[2]*1000:.1f} mm', (8, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, .65, (40, 255, 20), 2, cv2.LINE_AA)
        msg = self.bridge.cv2_to_imgmsg(overlay, 'bgr8')
        msg.header = rgb.header
        self.overlay.publish(msg)

    def measure(self, _req, res):
        try:
            if self.frames is None or time.monotonic() - self.arrived > 1.5:
                raise ValueError('Waiting for fresh synchronized RGB, aligned depth and CameraInfo')
            rgb, depth, info = self.frames
            frame = rgb.header.frame_id
            if (not frame or any(m.header.frame_id != frame or
                    (m.width, m.height) != (rgb.width, rgb.height) for m in (depth, info))):
                raise ValueError('RGB, aligned depth and camera intrinsics must share frame and resolution')
            if info.k[0] <= 0 or info.k[4] <= 0 or info.distortion_model not in (
                    'plumb_bob', 'rational_polynomial', ''):
                raise ValueError('Unsupported RGB intrinsics')
            stamp = Time.from_msg(rgb.header.stamp)
            now = self.get_clock().now()
            if not 0 <= (now - stamp).nanoseconds <= 2_000_000_000:
                raise ValueError('RGB timestamp is stale or in the future')
            to_plane = transform_matrix(self.tf.lookup_transform(self.plane, frame, stamp))
            to_base = transform_matrix(self.tf.lookup_transform(self.base, self.plane, stamp))
            image = self.bridge.imgmsg_to_cv2(rgb, 'bgr8')
            if depth.encoding not in ('16UC1', '32FC1'):
                raise ValueError('Unsupported aligned depth unit')
            metres = self.bridge.imgmsg_to_cv2(depth, 'passthrough').astype(float)
            if depth.encoding == '16UC1':
                metres *= .001
            valid = []
            reasons = []
            for roi, score in self.detector.boxes(image):
                try:
                    measurement = measure_depth(metres, roi, np.array(info.k).reshape(3, 3),
                                                np.array(info.d), to_plane, self.surface_size)
                    valid.append((*measurement, score))
                except ValueError as error:
                    reasons.append(str(error))
            if len(valid) != 1:
                detail = '; '.join(reasons[:3]) or 'check the supply image'
                raise ValueError(f'Expected one depth-verified B1, found {len(valid)}: {detail}')
            top, yaw, size, confidence = valid[0]
            self.publish_overlay(rgb, info, image, top, yaw, size, to_plane)
            position = to_base[:3, :3] @ top + to_base[:3, 3]
            rotation = Rotation.from_matrix(to_base[:3, :3]) * Rotation.from_euler('z', yaw)
            q = rotation.as_quat().tolist()
            res.top = PoseStamped()
            res.top.header.frame_id = self.base
            res.top.header.stamp = rgb.header.stamp
            res.top.pose = Pose(position=Point(**dict(zip('xyz', position.tolist()))),
                                orientation=Quaternion(**dict(zip('xyzw', q))))
            res.size = Vector3(**dict(zip('xyz', size.tolist())))
            res.confidence = confidence
            res.success, res.message = True, 'B1 top face measured'
        except (ValueError, cv2.error, TransformException) as error:
            res.message = str(error)
        return res


if __name__ == '__main__':
    rclpy.init()
    node = BoxCamera()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
