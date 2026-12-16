"""Run only inside the isolated Humble test container, with no CAN devices."""
import os
import time
import unittest

if set(os.listdir('/sys/class/net')) != {'lo'}:
    raise RuntimeError('Run in a --network none test container only')

import rclpy
from rclpy.node import Node
from action_msgs.msg import GoalStatus, GoalStatusArray
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import SetBool
from PyQt5.QtWidgets import QApplication
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from g2_startup import StartupPanel, JOINTS, DIAGNOSTICS, HoldWindow


class HoldTest(unittest.TestCase):
    def test_independent_measurements(self):
        h = HoldWindow()
        for i in range(151):
            t = (i+1)*20_000_000
            h.observe(t, .050)
            h.observe(t, .050)
        self.assertEqual(h.count, 151)
        self.assertEqual(h.max_gap, 20_000_000)
        h.observe(t+101_000_000, .051)
        self.assertEqual(h.count, 152)
        self.assertEqual(h.max_gap, 101_000_000)
        self.assertAlmostEqual(h.spread_mm, 1.)
        self.assertFalse(hasattr(h, 'stable'))


class Check(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init(domain_id=93)
        cls.app = QApplication([])

    @classmethod
    def tearDownClass(cls):
        rclpy.try_shutdown()

    def setUp(self):
        self.node = Node('g2_test_fixture')
        self.panel = StartupPanel()
        self.panel.timer.stop()
        self.cmd = []
        self.enabled = False
        self.actual = self.target = .072
        self.requests = []
        self.normal = True
        self.reports = []
        self.node.create_subscription(DiagnosticArray, DIAGNOSTICS, self.reports.append, 1)
        self.feed = True
        self.hold = False
        self.arm_offset = 0.
        self.pending_send = False
        self.sent = self.node.create_publisher(JointState, '/airbot/gripper/command_sent', 1)
        self.state = self.node.create_publisher(JointState, '/airbot/gripper/joint_states', 1)
        self.active = self.node.create_publisher(Bool, '/airbot/gripper/enabled', 1)
        self.arm = self.node.create_publisher(JointState, '/feedback/joint_states', 1)
        self.diag = self.node.create_publisher(DiagnosticArray, '/feedback/arm_status', 1)
        self.node.create_service(SetBool, '/airbot/gripper/set_enabled', self.enable)
        self.node.create_subscription(JointState, '/airbot/gripper/command', self.command, 1)
        self.tf = TransformBroadcaster(self.node)
        self.pump(1.4)
        self.assertEqual((self.requests, self.cmd), ([], []))
        self.assertTrue(self.panel.start.isEnabled(), self.panel.details.text())
        self.assertIn('902.5', self.panel.pose.text())

    def tearDown(self):
        self.panel.node.destroy_node()
        self.panel.deleteLater()
        self.node.destroy_node()

    def enable(self, req, reply):
        self.requests.append(req.data)
        self.enabled = req.data
        self.target = self.actual
        reply.success = True
        return reply

    def command(self, msg):
        self.cmd.append(msg.position[0])
        self.target = self.cmd[-1]
        self.pending_send = True

    def pump(self, duration, until=None):
        start = last = time.monotonic()
        while time.monotonic()-start < duration:
            now = time.monotonic()
            dt = now-last
            last = now
            stamp = self.node.get_clock().now().to_msg()
            arm = JointState(name=list(JOINTS), position=[self.arm_offset]*7)
            arm.header.stamp = stamp
            self.arm.publish(arm)
            status = 'arm_status=NORMAL(0x0), err_status=0' if self.normal else 'SINGULARITY_POINT(0x3)'
            motion = KeyValue(key='motion_status', value='1' if self.arm_offset else '0')
            d = DiagnosticArray(status=[DiagnosticStatus(name='arm', message=status, values=[motion])])
            d.header.stamp = stamp
            self.diag.publish(d)
            tf = TransformStamped()
            tf.header.frame_id, tf.child_frame_id = 'base_link', 'tcp_link'
            tf.header.stamp = stamp
            tf.transform.translation.z = .9025
            tf.transform.rotation.w = 1.
            self.tf.sendTransform(tf)
            self.active.publish(Bool(data=self.enabled))
            if self.feed:
                delta = max(-.005*dt, min(.005*dt, self.target-self.actual)) if self.enabled and not self.hold else 0.
                self.actual += delta
                m = JointState(name=['g2_joint'], position=[self.actual],
                               velocity=[delta/max(dt,1e-6)], effort=[-3.22])
                m.header.stamp = stamp
                self.state.publish(m)
                if self.pending_send and self.actual == self.target:
                    self.sent.publish(m)
                    self.pending_send = False
            for _ in range(4):
                rclpy.spin_once(self.node, timeout_sec=0.)
            self.panel.poll()
            self.app.processEvents()
            if until and until():
                break
            time.sleep(.015)

    def cycle(self, mode, low, seconds):
        self.panel.mode.setCurrentIndex(mode)
        self.panel.start.click()
        self.pump(seconds, lambda: self.panel.finished)
        self.assertTrue(self.panel.finished, self.panel.notice.text())
        self.assertEqual(self.requests, [True])
        self.assertEqual(len(self.cmd), 2)
        self.assertAlmostEqual(self.cmd[0], low)
        self.assertAlmostEqual(self.cmd[1], .072)
        self.assertAlmostEqual(self.actual, .072)
        self.panel.begin()
        self.pump(.15)
        self.assertEqual(len(self.cmd), 2)

    def test_quick(self):
        self.cycle(0, .067, 5.)

    def test_stationary_feedback_no_width_command(self):
        self.panel.motor.click()
        self.pump(3.6)
        self.assertEqual((self.requests, self.cmd), ([True], []))
        status = self.reports[-1].status[0]
        fields = {p.key: p.value for p in status.values}
        self.assertEqual(status.level, DiagnosticStatus.OK)
        self.assertNotIn('hold_stable', fields)
        self.assertEqual(float(fields['width_mm']), 72.)
        self.assertEqual(float(fields['sdk_effort']), -3.22)
        self.assertEqual(float(fields['speed_mm_s']), 0.)
        self.assertGreater(int(fields['hold_samples']), 30)
        self.assertIn('Observed', self.panel.hold_info.text())
        self.panel.arm_goal(GoalStatusArray(status_list=[GoalStatus(status=GoalStatus.STATUS_EXECUTING)]))
        self.pump(.2)
        self.assertEqual(self.panel.hold.count, 0)
        moving = {p.key: p.value for p in self.reports[-1].status[0].values}
        self.assertEqual(moving['nero_trajectory'], 'True')
        self.assertIn('sample_gap_ms', moving)
        self.feed = False
        self.pump(.3)
        stale = self.reports[-1].status[0]
        self.assertEqual(stale.level, DiagnosticStatus.STALE)
        self.assertNotIn('width_mm', {p.key for p in stale.values})
        self.assertEqual(self.cmd, [])

    def test_full(self):
        self.cycle(1, 0., 35.)

    def test_singular(self):
        self.normal = False
        self.pump(.25)
        self.panel.start.click()
        self.assertFalse(self.panel.start.isEnabled())
        self.assertFalse(self.panel.motor.isEnabled())
        self.panel.motor.click()
        self.pump(.1)
        self.assertEqual((self.requests, self.cmd), ([], []))

    def inject_fault(self, mode):
        self.panel.start.click()
        self.pump(.35)
        if mode == 'lost':
            self.feed = False
        elif mode == 'moved':
            self.arm_offset = .01
        else:
            self.hold = True
        self.pump(1.)
        self.assertEqual(self.requests, [True, False])
        self.assertFalse(self.panel.finished)
        self.assertEqual(len(self.cmd), 1)

    def test_lost_feedback(self):
        self.inject_fault('lost')

    def test_lost_enable(self):
        self.panel.start.click()
        self.pump(.35)
        self.enabled = False
        self.pump(.4)
        self.assertFalse(self.panel.finished)
        self.assertEqual(self.requests, [True, False])
        self.assertEqual(len(self.cmd), 1)

    def test_moving_arm(self):
        self.inject_fault('moved')

    def test_stall(self):
        self.inject_fault('stall')


if __name__ == '__main__':
    unittest.main()
