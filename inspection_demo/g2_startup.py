"""Operator-started G2 stroke check and measured NERO tool pose display."""
import importlib.util
import math
from pathlib import Path
import sys
import time

from ament_index_python.packages import get_package_prefix
from action_msgs.msg import GoalStatusArray
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import QApplication, QComboBox, QLabel, QPushButton, QVBoxLayout, QWidget
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformException, TransformListener

# Use the installed panel's single enable owner, heartbeat, and disable path.
pkg = 'airbot_gripper_control'
panel_path = Path(get_package_prefix(pkg))/'lib'/pkg/'gripper_panel.py'
spec = importlib.util.spec_from_file_location('airbot_g2_panel', panel_path)
base = importlib.util.module_from_spec(spec)
spec.loader.exec_module(base)
JOINTS = tuple(f'joint{i}' for i in range(1, 8))
ACTIVE = '/inspection/g2_check_active'
DIAGNOSTICS = '/inspection/g2_feedback'


class HoldWindow:
    """Report measurements only. No timing, speed or width pass criteria."""
    def __init__(self):
        self.clear()

    def clear(self):
        self.start = self.last = self.count = self.max_gap = 0
        self.low = self.high = None

    def observe(self, stamp, width):
        if stamp <= self.last:
            return
        if not self.count:
            self.start = stamp
            self.low = self.high = width
        else:
            self.max_gap = max(self.max_gap, stamp-self.last)
            self.low, self.high = min(self.low, width), max(self.high, width)
        self.last = stamp
        self.count += 1

    @property
    def spread_mm(self):
        return (self.high-self.low)*1000 if self.count else 0.


def scalar(values):
    return values[0] if len(values) == 1 and math.isfinite(values[0]) else None


class StartupPanel(base.Panel):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('NERO | G2 startup and manual control')
        self.phase = ''
        self.finished = False
        self.raw_at = self.active_at = self.health_at = self.joint_at = 0.
        self.active = False
        self.received_ns = 0
        self.arm = None
        self.at_rest = False
        self.arm_issue = 'Waiting for NERO'
        self.motor_status = None
        self.cycle_active = False
        self.node.create_service(SetBool, '/inspection/reserve_g2', self.reserve_cycle)
        self.running = False
        self.sent_ns = 0
        self.velocity = self.effort = None
        self.hold = HoldWindow()
        self.last_gap_ms = None
        self.stale_logged = False
        self.diagnostics = self.node.create_publisher(DiagnosticArray, DIAGNOSTICS, 1)
        self.tf = Buffer(node=self.node)
        self.listener = TransformListener(self.tf, self.node)
        self.node.create_subscription(JointState, '/feedback/joint_states', self.arm_state, 1)
        self.node.create_subscription(DiagnosticArray, '/feedback/arm_status', self.health, 1)
        self.node.create_subscription(DiagnosticArray, '/feedback/motor_status',
                                      lambda m: setattr(self, 'motor_status', m), qos_profile_sensor_data)
        self.node.create_subscription(GoalStatusArray,
            '/arm_controller/follow_joint_trajectory/_action/status', self.arm_goal,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.node.create_subscription(JointState, '/airbot/gripper/command_sent', self.on_sent, 1)
        self.busy = self.node.create_publisher(Bool, ACTIVE, 1)
        self.pose = QLabel('Waiting for base_link to tcp_link')
        self.details = QLabel('Waiting for feedback')
        self.telemetry = QLabel('Waiting for G2 measurements')
        self.hold_info = QLabel('Hold check idle')
        self.mode = QComboBox()
        self.mode.addItems(['Quick   /   close 5 mm, return to start',
                            'Full   /   close to 0 mm, open to 72 mm'])
        self.start = QPushButton('Clear jaws   /   Enable + check once')
        self.start.setEnabled(False)
        self.start.clicked.connect(self.begin)
        self.notice = QLabel('Empty jaws only. Keep clear. No motion on launch.')
        self.announced = 0.
        self.notice.setWordWrap(True)
        for i, widget in enumerate((self.pose, self.details, self.telemetry, self.hold_info,
                                    self.mode, self.start, self.notice)):
            self.layout().insertWidget(i, widget)
        self.setMinimumWidth(440)

    def reserve_cycle(self, request, response):
        # A reservation never enables or moves the hardware. The original
        # panel continues its heartbeat and the Disable button stays available.
        if request.data:
            issue = self.issue(time.monotonic(), manual=True)
            if (issue or self.phase or self.pending is not None or self.closing
                    or not self.active or not self.owns_enable):
                response.message = issue or 'G2 must be enabled, stationary and idle'
                return response
        self.cycle_active = request.data
        if not request.data and self.live_feedback(time.monotonic()):
            self.display_width(self.measured*1000)
        response.success = True
        return response

    def change_width(self, millimeters):
        if not self.cycle_active:
            super().change_width(millimeters)

    def arm_goal(self, msg):
        self.running = any(s.status in (1, 2, 3) for s in msg.status_list)
        if self.running:
            self.hold.clear()

    def age(self, stamp):
        return (self.node.get_clock().now().nanoseconds - Time.from_msg(stamp).nanoseconds)*1e-9

    def health(self, msg):
        if not -.04 <= self.age(msg.header.stamp) <= .25 or len(msg.status) != 1:
            self.at_rest = False
            self.arm_issue = 'NERO status unavailable'
            return
        s = msg.status[0]
        self.health_at = time.monotonic()
        # AGX MotionStatus.REACH_TARGET_POS_SUCCESSFULLY is reported as 0.
        data = {v.key: v.value for v in s.values}
        self.at_rest = data.get('motion_status') == '0'
        normal = (s.level == DiagnosticStatus.OK and data.get('arm_status') == '0'
                  and data.get('err_status') == '0')
        self.arm_issue = '' if normal else (s.message or 'Check NERO')
        if data.get('arm_status') == '6' and data.get('err_status') == '0':
            self.arm_issue = 'NERO brakes on | Enable NERO first'

    def arm_state(self, msg):
        if not -.04 <= self.age(msg.header.stamp) <= .25:
            return
        positions = dict(zip(msg.name, msg.position))
        q = tuple(positions.get(j, math.nan) for j in JOINTS)
        if not all(map(math.isfinite, q)):
            self.arm = None
            return
        self.arm, self.joint_at = q, time.monotonic()

    def on_sent(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if (self.phase in ('close', 'open') and stamp > self.command_ns
                and list(msg.name) == ['g2_joint'] and list(msg.position) == [self.target]):
            self.sent_ns = stamp

    def on_enabled(self, msg):
        if msg.data != self.active:
            self.hold.clear()
            self.last_gap_ms = None
            if not msg.data and self.running:
                self.node.get_logger().warning('G2 enable lost during NERO trajectory')
        self.active = msg.data
        self.active_at = time.monotonic()
        super().on_enabled(msg)

    def on_state(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if (stamp <= self.received_ns or not -.04 <= self.age(msg.header.stamp) < (.1 if self.active else .35)
                or list(msg.name) != ['g2_joint'] or len(msg.position) != 1
                or not 0 <= msg.position[0] <= .072):
            return
        super().on_state(msg)
        if self.received_ns:
            self.last_gap_ms = (stamp-self.received_ns)*1e-6
        self.received_ns = stamp
        self.raw_at = time.monotonic()
        self.velocity, self.effort = scalar(msg.velocity), scalar(msg.effort)
        if self.can_observe_hold(self.raw_at):
            self.hold.observe(stamp, self.measured)
        else:
            self.hold.clear()
        if self.phase in ('close', 'open') and self.target is not None:
            if self.measured != self.last_position:
                self.last_change, self.last_position = self.raw_at, self.measured
            if (self.target-self.initial)*(self.measured-self.initial) > 0:
                self.travel_seen = True

    def can_observe_hold(self, now):
        return (self.active and self.owns_enable and self.pending is None and not self.phase
                and not self.closing and not self.issue(now, manual=True))

    def update_feedback(self, now, publish):
        # The integrated driver stamps JointState with host CAN receipt time.
        # These gaps are between *delivered* samples, not a raw CAN loss count.
        age = (self.node.get_clock().now().nanoseconds-self.received_ns)*1e-6
        live = self.live_feedback(now)
        stale = self.active and not live
        if stale and not self.stale_logged:
            self.node.get_logger().warning(
                f'G2 feedback stale   /   age {age:.1f} ms   /   NERO trajectory {self.running}')
        self.stale_logged = stale
        h = self.hold
        if not live or not self.can_observe_hold(now):
            h.clear()
        if live:
            speed = '--' if self.velocity is None else f'{self.velocity*1000:+.2f}'
            load = '--' if self.effort is None else f'{self.effort:+.3f}'
            self.telemetry.setText(f'Speed {speed} mm/s   |   SDK effort {load}   |   Age {age:.0f} ms')
        else:
            self.telemetry.setText('G2 feedback missing or stale')
        if h.count:
            state = f'Observed {(h.last-h.start)*1e-9:.1f} s'
            self.hold_info.setText(f'{state}   |   Spread {h.spread_mm:.2f} mm   |   Max gap {h.max_gap*1e-6:.0f} ms')
        else:
            self.hold_info.setText('Hold check idle   |   Requires enabled G2 and stationary NERO')
        if not publish:
            return
        report = DiagnosticArray()
        report.header.stamp = self.node.get_clock().now().to_msg()
        fields = {'sample_ns': self.received_ns, 'age_ms': round(age, 2) if self.received_ns else None,
                  'nero_trajectory': self.running,
                  'enabled': self.active if now-self.active_at <= .25 else None,
                  'hold_samples': h.count,
                  'hold_max_gap_ms': round(h.max_gap*1e-6, 2) if h.count > 1 else None,
                  'hold_spread_mm': round(h.spread_mm, 3) if h.count else None}
        if live:
            fields.update(width_mm=round(self.measured*1000, 3), sample_gap_ms=self.last_gap_ms,
                          speed_mm_s=None if self.velocity is None else self.velocity*1000,
                          sdk_effort=self.effort)
        report.status = [DiagnosticStatus(
            name='NERO/G2 feedback', hardware_id='g2_joint',
            level=DiagnosticStatus.OK if live else DiagnosticStatus.STALE,
            message=self.hold_info.text() if live else self.telemetry.text(),
            values=[KeyValue(key=k, value=str(v)) for k, v in fields.items() if v is not None])]
        self.diagnostics.publish(report)

    def issue(self, now, *, manual=False):
        if self.cycle_active:
            return 'One cycle in progress'
        if self.running:
            return 'Arm trajectory active'
        if now-self.health_at > .3 or now-self.joint_at > .25:
            return 'Waiting for fresh NERO data'
        if self.arm_issue:
            return self.arm_issue
        motors = self.motor_status
        if motors is None or not -.04 <= self.age(motors.header.stamp) <= .25:
            return 'Waiting for NERO motor feedback'
        enabled = {s.name for s in motors.status if s.level == DiagnosticStatus.OK and s.message == 'enabled'}
        if len(motors.status) != len(JOINTS) or enabled != set(JOINTS):
            return f'NERO motors {len(enabled)}/7 | G2 locked'
        if self.arm is None or not self.at_rest:
            return 'NERO must be stationary'
        if not self.live_feedback(now, enabling=self.phase == 'enable'):
            return 'Waiting for fresh G2 data'
        if self.phase and self.phase != 'enable' and (
                not self.active or not self.owns_enable or now-self.raw_at > .12):
            return 'G2 lost enable or feedback'
        if not self.phase and self.active and not self.owns_enable:
            return 'G2 controlled elsewhere'
        if not manual and not self.phase and self.mode.currentIndex() == 0 and self.measured < .005:
            return 'Quick check needs at least 5 mm of opening'
        return ''

    def live_feedback(self, now, *, enabling=False):
        age = (self.node.get_clock().now().nanoseconds-self.received_ns)*1e-9
        return (self.received_ns > 0 and self.fresh() and now-self.active_at <= .25
                and -.04 <= age <= (.1 if self.active and not enabling else .35))

    def begin(self):
        now = time.monotonic()
        if (self.phase or self.finished or self.pending or self.closing or
                self.issue(now) or not self.client.service_is_ready()):
            return
        self.home = self.measured
        self.begin_ns = self.node.get_clock().now().nanoseconds
        self.low, self.high = ((self.home-.005, self.home) if self.mode.currentIndex() == 0
                               else (0., .072))
        self.phase, self.deadline = 'enable', now+2.
        self.busy.publish(Bool(data=True))
        self.start.setEnabled(False)
        self.mode.setEnabled(False)
        self.width.setEnabled(False)
        self.slider.setEnabled(False)
        self.notice.setText('Checking enable at measured opening...')
        if not self.owns_enable:
            self.enable(True)

    def step_to(self, phase, value, now):
        self.phase, self.sent_ns = phase, 0
        self.initial = self.measured
        self.travel_seen = False
        self.command_ns = self.node.get_clock().now().nanoseconds
        self.deadline = now + abs(value-self.measured)/.005 + 2.
        self.last_change, self.last_position = now, self.measured
        self.notice.setText(f'Check   /   {phase} to {value*1000:.1f} mm')
        self.change_width(value*1000)

    def abort(self, reason):
        self.phase = ''
        self.busy.publish(Bool(data=False))
        self.notice.setText('Stopped   /   '+reason)
        self.request_result('G2 check stopped: '+reason, failed=True)
        self.enable(False)

    def advance(self, now, issue):
        if issue or now >= self.deadline or self.closing:
            self.abort(issue or 'Timeout or panel closed')
        elif self.phase == 'enable':
            if self.pending is None and not self.owns_enable:
                self.abort('Enable failed or cancelled')
            elif (self.owns_enable and self.active and self.received_ns > self.begin_ns
                  and self.live_feedback(now)):
                self.step_to('close', self.low, now)
        elif (self.sent_ns and self.received_ns > self.sent_ns
              and (self.travel_seen or self.target == self.initial)):
            if self.phase == 'close':
                self.step_to('open', self.high, now)
            else:
                self.finished, self.phase = True, ''
                self.busy.publish(Bool(data=False))
                self.notice.setText('Commands sent. Check the measured opening.')
                self.request_result('G2 close/open commands sent. Verify physical travel.')
        elif now-self.last_change > .6:
            self.abort('No measured travel')

    def update_pose(self):
        try:
            tf = self.tf.lookup_transform('base_link', 'tcp_link', Time())
            if not -.04 <= self.age(tf.header.stamp) <= .5:
                self.pose.setText('TCP pose stale')
                return
            p, q = tf.transform.translation, tf.transform.rotation
            self.pose.setText(f'TCP xyz mm   {1000*p.x:.1f}   {1000*p.y:.1f}   {1000*p.z:.1f}\n'
                              f'Quaternion   {q.x:.3f}   {q.y:.3f}   {q.z:.3f}   {q.w:.3f}')
        except TransformException:
            self.pose.setText('TCP pose unavailable')

    def poll(self):
        # Joint feedback, diagnostics and TF run in addition to the normal G2 streams.
        for _ in range(12):
            if rclpy.ok() and not self.closing:
                rclpy.spin_once(self.node, timeout_sec=0.)
        super().poll()
        if not rclpy.ok() or self.closing:
            return
        now = time.monotonic()
        issue = self.issue(now)
        # Manual activation and width edits must not bypass the arm interlock.
        # Always leave disable available to an operator who enabled the motor.
        if self.issue(now, manual=True):
            if not self.owns_enable:
                self.motor.setEnabled(False)
            self.width.setEnabled(False)
            self.slider.setEnabled(False)
        self.update_pose()
        info = f'G2 {self.measured*1000:.2f} mm' if self.live_feedback(now) else 'G2 stale'
        self.details.setText(info+'  |  '+(issue or 'NERO target reached'))
        announce = now-self.announced > .1
        self.update_feedback(now, announce)
        if announce:
            self.busy.publish(Bool(data=bool(self.phase)))
            self.announced = now
        if self.phase:
            self.width.setEnabled(False)
            self.slider.setEnabled(False)
            self.advance(now, issue)
        self.mode.setEnabled(not self.phase and not self.finished)
        self.start.setEnabled(not self.finished and not self.phase and not issue
                              and self.pending is None and self.client.service_is_ready())


class Monitor(QWidget):
    """Read-only display for a running driver. No service calls or motor publishers."""
    def __init__(self, interface):
        import can
        super().__init__()
        self.node = Node('g2_measurement_view')
        self.bus = can.Bus(interface='socketcan', channel=interface, ignore_config=True,
                           can_filters=[{'can_id': 0x707, 'can_mask': 0x7ff, 'extended': False}])
        self.tf = Buffer(node=self.node)
        self.listener = TransformListener(self.tf, self.node)
        self.last_rx = self.last_stamp = self.last_arm = 0.
        self.rx_status = None
        self.count = 0
        self.width_mm = 0.
        self.node.create_subscription(JointState, '/airbot/gripper/joint_states', self.width_data, 1)
        self.node.create_subscription(DiagnosticArray, '/feedback/arm_status', self.arm_data, 1)
        self.setWindowTitle('NERO | G2 feedback')
        self.setStyleSheet('QWidget {background:#142434;color:#edf4fb;font:14px "DejaVu Sans";}'
                           'QLabel {padding:4px;}')
        self.setFixedWidth(424)
        layout = QVBoxLayout(self)
        title = QLabel('G2    /    Live feedback     •     Read only')
        title.setStyleSheet('font-weight:bold;color:#88ead4;font-size:16px;')
        self.pose, self.stroke, self.quality, self.arm = (QLabel() for _ in range(4))
        self.arm.setWordWrap(True)
        for w in [title, self.stroke, self.quality, self.pose, self.arm]:
            layout.addWidget(w)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.observe)
        self.timer.start(50)

    age = StartupPanel.age
    update_pose = StartupPanel.update_pose

    def width_data(self, msg):
        if list(msg.name)==['g2_joint'] and len(msg.position)==1 and 0 <= msg.position[0] <= .072:
            self.last_stamp = Time.from_msg(msg.header.stamp).nanoseconds*1e-9
            self.width_mm = msg.position[0]*1000

    def arm_data(self, msg):
        if msg.status and -.04 <= self.age(msg.header.stamp) <= .3:
            self.last_arm = time.monotonic()
            self.arm.setText(msg.status[0].message)
            self.arm.setStyleSheet('color:#88ead4' if 'arm_status=NORMAL(0x0), err_status=0' ==
                                   msg.status[0].message else 'color:#ffb56e')

    def observe(self):
        if not rclpy.ok():
            self.close()
            return
        for _ in range(24):
            rclpy.spin_once(self.node, timeout_sec=0.)
        for _ in range(64):
            m = self.bus.recv(0.)
            if m is None:
                break
            d = m.data
            if (m.is_remote_frame or m.is_error_frame or len(d)!=8 or d[0]&15!=7
                    or (d[:2]==bytes([7,0]) and d[2] in (0x33,0x55,0xaa))):
                continue
            self.last_rx, self.rx_status = m.timestamp, d[0] >> 4
            self.count += 1
        age = time.time()-self.last_rx
        limit = .1 if self.rx_status==1 else .35
        latest = (self.rx_status in (0,1) and 0 <= age <= limit and
                  0 <= time.time()-self.last_stamp <= limit)
        if latest:
            self.stroke.setText(f'G2   {self.width_mm:.2f} mm     |     Each jaw   {self.width_mm/2:.2f} mm')
            self.quality.setText(f"G2 motor {'ON' if self.rx_status else 'OFF'}   |   CAN {age*1000:.0f} ms   |   {self.count} replies")
        else:
            self.stroke.setText('G2 measurement unavailable')
            self.quality.setText('Waiting for fresh CAN and ROS feedback')
        if time.monotonic()-self.last_arm > .4:
            self.arm.setText('Arm status unavailable')
        self.update_pose()

    def closeEvent(self, event):
        self.timer.stop()
        self.bus.shutdown()
        event.accept()


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--monitor', metavar='CAN', help='display only, no motor control')
    options = parser.parse_args()
    rclpy.init(args=[])
    app = QApplication([sys.argv[0]])
    panel = Monitor(options.monitor) if options.monitor else StartupPanel()
    panel.show()
    try:
        app.exec_()
    finally:
        panel.node.destroy_node()
        rclpy.try_shutdown()
