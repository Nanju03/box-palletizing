"""End-to-end field interfaces with isolated synthetic RGB-D, NERO and G2 peers."""

import json
import math
import os
from pathlib import Path
from unittest.mock import patch
import signal
import subprocess
import sys
import tempfile
import threading
from xml.etree import ElementTree as ET
import time

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Bool
from std_srvs.srv import SetBool
from tf2_ros import StaticTransformBroadcaster
import yaml

from detect_b1 import Detector
from g2_effort import EffortWindow, check_effort, reference
from field_runtime import (HERE, ARM_JOINTS, ARM, CELL, G2, G2_SENT, OPTICAL, cad_camera_origin, calibration,
                           frame_pose, origin, transform_message)
from field_pick import BOX, PLACED, FieldMission, PlanningSceneComponents, geometry
from nero_g2_calibration.solve import encode_transform


class Peers(Node):
    def __init__(self):
        super().__init__('isolated_field_fixture')
        self.q = np.array([.08, .25, -.1, 0., 0., 0., 0.])
        self.cmd = self.q.copy()
        self.stroke = self.goal = .04
        self.gate = False
        self.arm_writes = self.grip_writes = 0
        self.contact = True
        self.effort_override = None
        self.arm_pub = self.create_publisher(JointState, ARM, 10)
        self.g2_pub = self.create_publisher(JointState, G2, 10)
        self.sent = self.create_publisher(JointState, G2_SENT, 1)
        self.pending = False
        self.diag = self.create_publisher(DiagnosticArray, '/feedback/arm_status', 1)
        self.enabled = self.create_publisher(Bool, '/airbot/gripper/enabled', 10)
        self.create_subscription(JointState, '/control/joint_states', self.arm_cmd, 1)
        self.create_subscription(JointState, '/airbot/gripper/command', self.g2_cmd, 1)
        self.create_service(SetBool, '/control_enable', self.enable)
        self.create_timer(.0125, self.tick)
        self.bridge = CvBridge()
        prefix = '/nero_supply/d435'
        self.rgb = self.create_publisher(Image, prefix+'/color/image_raw', 3)
        self.depth = self.create_publisher(Image, prefix+'/aligned_depth_to_color/image_raw', 3)
        self.info = self.create_publisher(CameraInfo, prefix+'/color/camera_info', 3)
        self.bgr, self.depth_mm = self.sample()
        self.create_timer(.12, self.images)
        tf = np.eye(4)
        tf[:3, :3] = Rotation.from_euler('xyz', [-90, 0, -90], degrees=True).as_matrix()
        tf[:3, 3] = [.013, .016, 0.]
        pose = transform_message(OPTICAL, tf, self.get_clock().now().to_msg())
        pose.header.frame_id = 'd435_link'
        self.driver_tf = StaticTransformBroadcaster(self)
        self.driver_tf.sendTransform(pose)

    def sample(self):
        base = np.full((240, 320, 3), (89, 97, 92), np.uint8)
        depth = np.full((240, 320), 550, dtype=np.uint16)
        contour = cv2.boxPoints(((160, 120), (.07*510/.51, .045*510/.51), -14)).round().astype('int32')
        cv2.fillConvexPoly(base, contour, (75, 145, 198))
        cv2.polylines(base, [contour], True, (52, 82, 108), 1, cv2.LINE_AA)
        cv2.fillConvexPoly(depth, contour, 510)
        assert list(Detector(HERE/'b1_head.onnx').boxes(base)), 'synthetic B1 should be recognized'
        return base, depth

    def images(self):
        stamp = self.get_clock().now().to_msg()
        rgb = self.bridge.cv2_to_imgmsg(self.bgr, 'bgr8')
        depth = self.bridge.cv2_to_imgmsg(self.depth_mm, '16UC1')
        info = CameraInfo(width=320, height=240, k=[510., 0., 160., 0., 510., 120., 0., 0., 1.],
                          distortion_model='plumb_bob', d=[0.]*5)
        for msg, pub in ((rgb, self.rgb), (depth, self.depth), (info, self.info)):
            msg.header.frame_id, msg.header.stamp = OPTICAL, stamp
            pub.publish(msg)

    def enable(self, req, res):
        self.gate = req.data
        res.success = True
        return res

    def arm_cmd(self, msg):
        self.arm_writes += 1
        if self.gate:
            lookup = dict(zip(msg.name, msg.position))
            self.cmd = np.array([lookup[n] for n in ARM_JOINTS])

    def g2_cmd(self, msg):
        self.grip_writes += 1
        self.goal = msg.position[0]
        self.pending = True

    def tick(self):
        stamp = self.get_clock().now().to_msg()
        last = self.q.copy()
        self.q += np.clip(self.cmd-self.q, -.025, .025)
        arm = JointState(name=list(ARM_JOINTS), position=self.q.tolist(), velocity=((self.q-last)*80).tolist())
        arm.header.stamp = stamp
        self.arm_pub.publish(arm)
        msg = DiagnosticArray(status=[DiagnosticStatus(name='arm', values=[
            KeyValue(key='motion_status', value='0' if np.array_equal(self.q, self.cmd) else '1')])])
        msg.header.stamp = stamp
        self.diag.publish(msg)
        target = max(self.goal, .045-.02644) if self.contact else self.goal
        delta = float(np.clip(target-self.stroke, -.0002, .0002))
        self.stroke += delta
        effort = -3. if target > self.goal else -.2
        if self.effort_override is not None:
            effort = self.effort_override
        jaw = JointState(name=['g2_joint'], position=[self.stroke], velocity=[delta*80], effort=[effort])
        jaw.header.stamp = stamp
        self.g2_pub.publish(jaw)
        if self.pending and self.stroke == target:
            sent = JointState(name=['g2_joint'], position=[self.goal])
            sent.header.stamp = stamp
            self.sent.publish(sent)
            self.pending = False
        self.enabled.publish(Bool(data=True))


def start_background(path, mode, log):
    entry = ('import sys,pathlib,field_runtime as f; f.CONFIG=pathlib.Path(sys.argv.pop(1)); '
             'raise SystemExit(f.main())')
    return subprocess.Popen([sys.executable, '-u', '-c', entry, str(path), mode],
                            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)


def effort_tests():
    # Synthetic numbers live only in this isolated fixture, never in field_setup.yaml.
    fixture = dict(samples_per_event=3, grip=dict(empty=[-.3, -.1], held=[-4., -2.]),
                   release=dict(empty=[-.4, 0.], held=[-4., -2.]))
    for config in (None, dict(fixture, samples_per_event=0), dict(fixture, grip=dict(empty=[1], held=[1])),
                   dict(fixture, grip=dict(empty=[1], held=[float('nan')])), dict(fixture, grip=dict(empty=[1]))):
        try:
            reference({'g2_effort': config}, 'grip')
        except ValueError:
            pass
        else:
            raise AssertionError('invalid calibration accepted')
    count, ranges = reference({'g2_effort': fixture}, 'grip')
    w = EffortWindow(count)
    for stamp, v in [(9, 10), (10, 10), (11, -3), (11, 10), (12, -50), (11, 10)]:
        assert w.feed(10, stamp, [v]) is None
    assert w.feed(10, 13, [-2.5]) == -3. and w.feed(10, 14, [0.]) is None
    for bad in ([], [float('nan')], [0., 0.]):
        try:
            EffortWindow(1).feed(10, 11, bad)
        except RuntimeError:
            pass
        else:
            raise AssertionError('bad feedback accepted')
    try:
        w.feed(20, 21, [1.])
    except RuntimeError:
        pass
    else:
        raise AssertionError('changed command accepted')
    try:
        check_effort('grip', 3., ranges)
    except RuntimeError as exc:
        assert '판정 불가' in str(exc)
    else:
        raise AssertionError('unseen signed effort accepted')
    print('PASS 부하 기준 미입력·겹침, 누락·중복·역순·명령 변경, 부호 및 미확인 값 검사', flush=True)
    return fixture


def run_tests():
    if os.environ.get('ROS_DOMAIN_ID') != '119' or set(os.listdir('/sys/class/net')) != {'lo'}:
        raise RuntimeError('test는 네트워크가 격리된 run_field.sh test에서만 실행합니다.')
    cfg = yaml.safe_load((HERE/'field_setup.yaml').read_text())
    cfg['g2_effort'] = effort_tests()
    try:
        calibration(dict(cfg, calibration_file=None))
    except ValueError:
        pass
    else:
        raise AssertionError('missing calibration accepted')
    links = {j.find('child').get('link'): j for j in ET.parse(CELL/'photo_cell.urdf').getroot().findall('joint')}
    cad_optical = np.linalg.inv(origin('nero_base_link', links)) @ origin('d435_supply_color_optical_frame', links)
    known_mount = np.linalg.inv(origin('d435_supply_bracket', links)) @ origin('d435_supply', links)
    assert np.allclose(cad_camera_origin(cad_optical), known_mount)
    tilt = np.eye(4)
    tilt[:3, :3] = Rotation.from_euler('xyz', [11, -8, 149], degrees=True).as_matrix()
    tilt[:3, 3] = [.2, -.25, .03]
    center, pick, hover = geometry(tilt, np.array([.070, .045, .040]), cfg)
    assert np.allclose(center[:3, 3], tilt[:3, 3]-.02*tilt[:3, 2])
    assert np.allclose(pick[:3, 2], -tilt[:3, 2])
    assert abs(np.dot(pick[:3, 0], tilt[:3, 1])) > .99999
    print('PASS 미보정 입력 거절, 경사진 바닥의 중심·짧은 축·높이', flush=True)
    with tempfile.TemporaryDirectory(prefix='field-fixture-') as tmp:
        temp = Path(tmp)
        cfg.update(supply_xyz_mm=[153, -356, -13.5], station_input_xyz_mm=[298.1, -82.5, 115],
                   tcp_z_mm=140.5, jaw_zero_gap_mm=26.44, calibration_file=str(temp/'calibration.json'))
        base_optical = frame_pose(cfg, 'supply')
        base_optical[2, 3] += .55
        base_optical[:3, :3] = Rotation.from_euler('x', math.pi).as_matrix()
        Path(cfg['calibration_file']).write_text(json.dumps(dict(schema_version=1, base_frame='base_link',
            optical_frame=OPTICAL, base_to_optical=encode_transform(base_optical))))
        path = temp/'fixture.yaml'
        path.write_text(yaml.safe_dump(cfg))
        rclpy.init(args=[])
        peer = Peers()
        executor = rclpy.executors.SingleThreadedExecutor()
        executor.add_node(peer)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        jobs = []
        mission = None
        try:
            for mode in ('perception', 'moveit'):
                log = open(temp/(mode+'.log'), 'w')
                jobs.append((start_background(path, mode, log), log))
            mission = FieldMission(cfg)
            if not mission.measure.wait_for_service(timeout_sec=25.) or not mission.plan.wait_for_service(timeout_sec=25.):
                raise RuntimeError('Fixture startup failed')
            overlay = []
            mission.create_subscription(Image, '/inspection/b1_measurement_image', overlay.append, 1)
            deadline = time.monotonic()+8.
            while True:
                try:
                    data = mission.observe()
                    break
                except RuntimeError:
                    if time.monotonic() >= deadline:
                        raise
                    time.sleep(.1)
            if not overlay:
                mission.observe()
            assert overlay and overlay[-1].header.frame_id == OPTICAL
            assert np.array_equal(peer.bridge.imgmsg_to_cv2(overlay[-1], 'bgr8')[120, 160], [40, 255, 20])
            top, size, center, pick, hover, yaw = data
            assert np.linalg.norm(top[:3, 3]-[.153, -.356, .0265]) < .002
            assert abs(size[2]-.04) < .001 and abs(yaw-104) < 2, (size, yaw)
            # Drive the real CLI and assert the displayed overlay. No physical display
            # is required when this field regression runs in a network-isolated container.
            view = """import sys, pathlib, cv2, field_runtime as f
def check_image(title, image):
    assert image.shape == (240,320,3) and list(image[120,160]) == [40,255,20]
    print('PASS CLI center overlay')
cv2.imshow = check_image
cv2.waitKey = lambda _: 13
cv2.destroyAllWindows = lambda: None
f.CONFIG = pathlib.Path(sys.argv.pop(1))
raise SystemExit(f.main())
"""
            cli = subprocess.run([sys.executable, '-c', view, str(path), 'measure', '--view',
                                  '--reference-mm', '153', '-356', '26.5', '--reference-yaw-deg', '104'],
                                 capture_output=True, text=True, timeout=20)
            assert cli.returncode == 0 and 'PASS CLI center overlay' in cli.stdout, (cli.stdout, cli.stderr)
            print('PASS measure --view · XYZ/각도 실측 비교와 표시 영상', flush=True)
            # While the CLI worked, this node's executor was idle. Drain fresh feedback.
            until = time.monotonic()+.35
            while time.monotonic()<until:
                rclpy.spin_once(mission, timeout_sec=.02)
            mission.prepare_scene(center, size, True)
            mission.move('격리 접근 계획', hover, execute=False)
            assert peer.grip_writes == peer.arm_writes == 0
            print('PASS 실제 YOLO/깊이/보정 TF/MoveIt 접근 계획, 팔·G2 명령 0건', flush=True)
            saved = mission.expected_camera.copy()
            mission.expected_camera[0, 3] += .02
            try:
                mission.observe()
            except ValueError as error:
                assert OPTICAL in str(error)
            else:
                raise AssertionError('wrong selected camera calibration accepted')
            mission.expected_camera = saved
            # Use automatic replies only on these isolated synthetic peers.
            def confirm(token, text):
                print('모의 현장 확인', token, flush=True)
                if token == 'GRIP':
                    # Simulate an empty-like load in transit. No grip classifier may run.
                    peer.effort_override = -.2
                elif token == 'OPEN':
                    assert mission.gripper.effort[0] == -.2
                    peer.effort_override = None

            mission.confirm = confirm
            with patch('field_pick.check_effort', wraps=check_effort) as judge:
                mission.transfer(top, size, center, pick, hover)
                assert [c.args[0] for c in judge.call_args_list] == ['grip', 'release']
            print('PASS 처음 열기·이송 중 빈손 부하 판정 0회, 잡기·놓기 각 1회', flush=True)
            scene = mission.read(PlanningSceneComponents.WORLD_OBJECT_NAMES | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
            assert not scene.robot_state.attached_collision_objects
            ids = [o.id for o in scene.world.collision_objects]
            assert PLACED in ids and BOX not in ids, ids
            assert peer.grip_writes == 3 and peer.arm_writes > 0
            # A failed grasp cannot advance to the lifting stage.
            peer.contact = False
            try:
                mission.jaws(.042, contact=.045)
            except RuntimeError as error:
                assert '미충족' in str(error)
            else:
                raise AssertionError('free-air closure accepted as contact')
            # Open width alone cannot prove a release.
            peer.effort_override = -3.
            try:
                mission.jaws(.063, clear_width=.045, release=True)
            except RuntimeError as error:
                assert '놓기 조건 미충족' in str(error)
            else:
                raise AssertionError('release accepted despite held effort')
            print('PASS 격리 모의 이송·수직 퇴피·놓은 상자 장면, 헛집기·놓기 실패 거절', flush=True)
        except BaseException:
            for _, log in jobs:
                print(log.name)
                print('\n'.join(Path(log.name).read_text(errors='replace').splitlines()[-23:]))
            raise
        finally:
            for proc, log in jobs:
                if proc.poll() is None:
                    os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    if proc.poll() is None:
                        os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
                log.close()
            if mission:
                mission.destroy_node()
            executor.shutdown()
            thread.join(timeout=1)
            peer.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    run_tests()
