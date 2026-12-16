"""Gazebo PTY endpoint for the bench's Robot frames, driven by measured joint angles."""

import math
import os
import pty
import time
import tty

import rclpy
from geometry_msgs.msg import Wrench
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

from prepare_sim import AXIS, WORK

STEP = 2 * math.pi / 3


class SimBench(Node):
    def __init__(self):
        super().__init__('gazebo_inspection_bench')
        self.master, self.slave = pty.openpty()
        tty.setraw(self.slave)
        os.set_blocking(self.master, False)
        (WORK / 'bench-port').symlink_to(os.ttyname(self.slave))
        self.raw = b''
        self.station = -1
        self.seq = self.last_id = 0
        self.state = 'UNHOMED'
        self.command = self.last_verb = self.last_result = ''
        self.q = self.speed = self.target = 0.
        self.last_feedback = self.still_since = self.start = 0.
        self.left_mark = False
        self.detected = False
        self.pub = self.create_publisher(Wrench, '/sim_bench/torque', 5)
        self.create_subscription(JointState, '/sim_bench/joint_states', self.feedback, qos_profile_sensor_data)
        self.create_timer(.02, self.tick)
        self.reply('BOOT,ROBOT')

    def reply(self, line):
        os.write(self.master, (line + '\n').encode('ascii'))

    def drive(self):
        wrench = Wrench()
        if time.monotonic() - self.last_feedback < 1.:
            error = math.remainder(self.target-self.q, 2*math.pi)
            desired_speed = max(-.55, min(.55, 2.5*error))
            wrench.torque.z = max(-.10, min(.10, .26*(desired_speed-self.speed)))
        self.pub.publish(wrench)

    def feedback(self, msg):
        if AXIS not in msg.name:
            return
        idx = msg.name.index(AXIS)
        if idx >= len(msg.velocity):
            return
        self.q = msg.position[idx]
        self.speed = msg.velocity[idx]
        self.last_feedback = time.monotonic()
        self.detected = abs(math.remainder(self.q, STEP)) < .015
        if not self.command:
            return
        self.left_mark |= not self.detected
        now = self.get_clock().now().nanoseconds * 1e-9
        if ((self.command == 'INDEX' and not self.left_mark) or not self.detected or abs(self.speed) > .02 or
                abs(math.remainder(self.q-self.target, 2*math.pi)) > .012):
            self.still_since = 0.
            return
        if not self.still_since:
            self.still_since = now
        if now - self.still_since < .18:
            return
        if self.command == 'HOME':
            self.station = self.seq = 0
        else:
            self.station = (self.station+1) % 3
            self.seq += 1
        self.last_result = f'DONE,{self.last_id},{self.command},{self.station},{self.seq}'
        self.state, self.command = 'READY', ''
        self.reply(self.last_result)

    def receive(self, line):
        fields = line.split(',')
        cmd = fields[0]
        if cmd == 'STATUS':
            self.reply(f'STATUS,{self.state},{self.station},{self.seq},0,'
                       f'{int(not self.detected)},{int(self.detected)},-,ROBOT,{self.last_id}')
            return
        if cmd == 'STOP':
            self.target = self.q
            if self.command:
                self.last_result = f'FAULT,{self.last_id},STOPPED,-1,{self.seq}'
                self.reply(self.last_result)
            self.command, self.state, self.station = '', 'UNHOMED', -1
            self.reply(f'STOPPED,REHOME,-1,{self.seq}')
            return
        if cmd not in ('HOME', 'INDEX') or len(fields) != 2 or not fields[1].isdecimal():
            self.reply('ERR,0,COMMAND')
            return
        number = int(fields[1])
        if number == self.last_id and number > 0 and cmd == self.last_verb:
            self.reply(self.last_result or f'ACK,{number},{cmd}')
            return
        if self.command or number <= self.last_id or not 0 < number <= 2**32-1:
            self.reply(f'ERR,{number},BUSY' if self.command else f'ERR,{number},STALE_ID')
            return
        if time.monotonic() - self.last_feedback > 1.0:
            self.reply(f'ERR,{number},NO_FEEDBACK')
            return
        if cmd == 'INDEX' and self.station < 0:
            self.reply(f'ERR,{number},HOME_REQUIRED')
            return
        self.command, self.last_verb, self.last_result = cmd, cmd, ''
        self.last_id = number
        self.target = 0. if cmd == 'HOME' else self.q - STEP
        self.still_since, self.left_mark = 0., not self.detected
        self.start = time.monotonic()
        self.state = 'HOMING' if cmd == 'HOME' else 'INDEXING'
        self.reply(f'ACK,{number},{cmd}')

    def tick(self):
        self.drive()
        try:
            self.raw += os.read(self.master, 512)
        except BlockingIOError:
            pass
        while b'\n' in self.raw:
            line, self.raw = self.raw.split(b'\n', 1)
            self.receive(line.decode('ascii').strip())
        if self.command and time.monotonic() - self.start > 22:
            self.target = self.q
            self.state, self.station, self.command = 'FAULT', -1, ''
            self.last_result = f'FAULT,{self.last_id},INDEX_NOT_FOUND,-1,{self.seq}'
            self.reply(self.last_result)

    def destroy_node(self):
        (WORK / 'bench-port').unlink(missing_ok=True)
        os.close(self.master)
        os.close(self.slave)
        return super().destroy_node()


if __name__ == '__main__':
    rclpy.init()
    node = SimBench()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
