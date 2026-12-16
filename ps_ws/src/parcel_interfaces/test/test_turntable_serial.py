"""Exercise the installed Humble service against Bench and Robot firmware frames over a PTY."""

import os
import pty
import select
import subprocess
import threading
import time

import rclpy
from parcel_interfaces.srv import TurntableCommand


class Board:
    def __init__(self, mode):
        self.master, self.slave = pty.openpty()
        self.path = os.ttyname(self.slave)
        self.mode = mode
        self.station = -1
        self.sequence = self.last_id = 0
        self.active = None
        self.sent = []
        self.running = True
        self.reader = threading.Thread(target=self.loop, daemon=True)
        self.reader.start()

    def emit(self, text):
        os.write(self.master, (text + '\r\n').encode())

    def loop(self):
        data = b''
        while self.running:
            if not select.select([self.master], [], [], 0.05)[0]:
                continue
            data += os.read(self.master, 1024)
            while b'\n' in data:
                line, data = data.split(b'\n', 1)
                cmd = line.decode().strip().split(',')
                if cmd[0] == 'STATUS':
                    state = ('INDEXING' if self.active else
                             'UNHOMED' if self.station < 0 else 'READY')
                    status = f'STATUS,{state},{self.station},{self.sequence},0,0,1,-'
                    if self.mode == 'ROBOT':
                        status += f',ROBOT,{self.last_id}'
                    self.emit(status)
                    continue
                self.sent.append(cmd)
                if cmd[0] == 'STOP':
                    self.station = -1
                    self.active = None
                    self.emit(f'STOPPED,REHOME,-1,{self.sequence}')
                elif cmd[0] in ('HOME', 'INDEX'):
                    assert len(cmd) == (2 if self.mode == 'ROBOT' else 1), cmd
                    if self.mode == 'ROBOT':
                        self.last_id = int(cmd[1])
                        self.emit(f'ACK,{cmd[1]},{cmd[0]}')
                    self.active = cmd

    def finish(self):
        cmd = self.active
        assert cmd is not None
        if cmd[0] == 'HOME':
            self.station = self.sequence = 0
        else:
            self.station = (self.station + 1) % 3
            self.sequence += 1
        self.active = None
        prefix = f'{self.last_id},' if self.mode == 'ROBOT' else ''
        self.emit(f'DONE,{prefix}{cmd[0]},{self.station},{self.sequence}')

    def close(self):
        self.running = False
        self.reader.join(1)
        os.close(self.master)
        os.close(self.slave)


def until(node, predicate, timeout=4.0):
    end = time.monotonic() + timeout
    while not predicate():
        assert time.monotonic() < end, 'timed out awaiting event'
        rclpy.spin_once(node, timeout_sec=0.02)


def exercise(mode):
    board = Board(mode)
    bridge = subprocess.Popen(['ros2', 'run', 'parcel_interfaces', 'turntable_serial',
                               '--ros-args', '-p', f'port:={board.path}',
                               '-p', 'motion_timeout:=1.5'], start_new_session=True)
    node = rclpy.create_node('serial_bridge_test')
    client = node.create_client(TurntableCommand, '/turntable/command')

    def request(verb, session='', number=0, clear=False, placed=False):
        return client.call_async(TurntableCommand.Request(
            command=verb, session=session, request_id=number,
            arm_clear=clear, parcel_placed=placed))

    def result(future):
        until(node, future.done)
        return future.result()

    try:
        assert client.wait_for_service(timeout_sec=8.0)
        end = time.monotonic() + 5.0
        while True:
            state = result(request('STATUS'))
            if state.success:
                break
            assert time.monotonic() < end
            time.sleep(0.1)
        assert state.mode == mode and state.station == -1 and not board.sent
        session, first = state.session, state.next_id
        assert not result(request('HOME', session, first)).success
        assert not result(request('INDEX', session, first, True, True)).success
        home = request('HOME', session, first, True)
        until(node, lambda: board.active)
        assert not home.done()
        board.finish()
        home_result = result(home)
        assert home_result.success and home_result.station == 0
        number = home_result.next_id
        assert not result(request('INDEX', session, number, True, False)).success
        index = request('INDEX', session, number, True, True)
        until(node, lambda: board.active)
        assert not result(request('INDEX', session, number, True, True)).success
        if mode == 'ROBOT':
            board.emit(f'DONE,{number + 1},INDEX,1,1')
        rclpy.spin_once(node, timeout_sec=0.1)
        assert not index.done()
        board.finish()
        done = result(index)
        assert done.success and (done.station, done.index_seq) == (1, 1)
        assert result(request('INDEX', session, number, True, True)).success
        assert [c[0] for c in board.sent] == ['HOME', 'INDEX']
        pending = request('INDEX', session, done.next_id, True, True)
        until(node, lambda: board.active)
        stop = request('STOP')
        assert not result(pending).success
        assert result(stop).success
        until(node, lambda: result(request('STATUS')).success)
        state = result(request('STATUS'))
        assert state.station == -1 and not result(request(
            'INDEX', session, state.next_id, True, True)).success
        home = request('HOME', session, state.next_id, True)
        until(node, lambda: board.active)
        assert not result(home).success  # ACK without DONE must time out.
        board.active = None
        board.station = -1
        board.last_id = 0
        board.emit(f'BOOT,{mode}')
        until(node, lambda: result(request('STATUS')).session != session)
        assert not result(request('HOME', session, 1, True)).success
        print(f'{mode}: framing, HOME, guarded INDEX, ACK/DONE, duplicate, STOP, timeout, reboot passed',
              flush=True)
    finally:
        import signal
        os.killpg(bridge.pid, signal.SIGINT)
        bridge.wait(4)
        node.destroy_node()
        board.close()


if __name__ == '__main__':
    rclpy.init()
    for operating_mode in ('BENCH', 'ROBOT'):
        exercise(operating_mode)
    rclpy.shutdown()
