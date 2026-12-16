"""Observe wrist CAN traffic and optionally verify G2 address registers."""

import argparse
from collections import Counter
import math
import sys
import time

import can
from pyAgxArm.protocols.can_protocol.comms.can20_canfd import CanFdMessage, DEFAULT_RESPONSE_ID
from pyAgxArm.protocols.can_protocol.drivers.effector.agx_gripper.default.parser import Parser
from pyAgxArm.utiles.fps import FPSManager

ARM_STATE = 0x2A9
AGX_GRIPPER_STATE = 0x2A8
G2_MOTOR_ID = 7
G2_REPLY = 0x707
G2_REGISTER_REQUEST = 0x7FF
G2_REGISTER_READ = 0x33
G2_LISTEN_CAN_ID = 0x08
G2_FEEDBACK_CAN_ID = 0x07


def standard_rx_data(frame):
    return (frame.is_rx and not frame.is_extended_id and not frame.is_remote_frame
            and not frame.is_error_frame and not frame.is_fd and frame.dlc == len(frame.data))


def register_read_frame(motor_id, register):
    return can.Message(arbitration_id=G2_REGISTER_REQUEST, is_extended_id=False,
                       data=motor_id.to_bytes(2, 'little') + bytes((G2_REGISTER_READ, register)))


def register_read_value(frame, motor_id, feedback_id, register):
    if (not standard_rx_data(frame) or frame.arbitration_id != feedback_id or frame.dlc != 8
            or frame.data[:4] != motor_id.to_bytes(2, 'little') + bytes((G2_REGISTER_READ, register))):
        return None
    return int.from_bytes(frame.data[4:], 'little')


def reply_fragments(payload):
    packet = CanFdMessage(G2_REPLY, payload, tunnel_id=DEFAULT_RESPONSE_ID)
    return [bytes(frame.data) for frame in packet.msgs]


class WristCapture:
    def __init__(self):
        self.counts = Counter()
        self.samples = {}
        self.agx = Parser(FPSManager())
        self.agx_range = {}
        self.header = reply_fragments(bytes(8))[0]
        self.fragments = []

    def candidate(self, route, data):
        # The direct bench capture included both motor states and register replies.
        if len(data) == 8 and data[0] & 0x0F == G2_MOTOR_ID:
            self.counts[route] += 1
            self.samples[route] = data.hex(' ')

    def feed(self, frame):
        if not standard_rx_data(frame):
            return
        data = bytes(frame.data)
        if frame.arbitration_id == ARM_STATE and len(data) == 8:
            self.counts['arm'] += 1
        elif frame.arbitration_id == AGX_GRIPPER_STATE and len(data) == 8 and data[7] in (0, 1):
            state = self.agx.parse_packet(frame).msg
            unit = 'mm' if state.mode == 'width' else 'deg'
            value = state.value * 1000 if state.mode == 'width' else state.value
            low, high = self.agx_range.get(unit, (value, value))
            self.agx_range[unit] = (min(value, low), max(value, high))
            self.counts['agx'] += 1
        elif frame.arbitration_id == G2_REPLY:
            self.candidate('direct', data)
        elif frame.arbitration_id == DEFAULT_RESPONSE_ID:
            self.counts['fragments'] += 1
            if data == self.header:
                self.fragments = [data]
            elif self.fragments:
                self.fragments.append(data)
                if len(self.fragments) == 4:
                    payload = self.fragments[1][1:] + self.fragments[2][1:]
                    # Compare the entire canonical encoding, including sequence,
                    # inner ID, chunk lengths and CRC, before reporting a candidate.
                    if len(payload) == 8 and self.fragments == reply_fragments(payload):
                        self.candidate('tunneled', payload)
                    self.fragments.clear()


def observe(bus, capture, seconds, matches=None):
    deadline = time.monotonic() + seconds
    while (remaining := deadline - time.monotonic()) > 0:
        frame = bus.recv(timeout=remaining)
        if frame is None:
            break
        capture.feed(frame)
        if matches is not None and matches(frame):
            return True
    return False


def verify_g2(bus, capture, interface, motor_id, feedback_id, seconds):
    registers = (('listen_can_id', G2_LISTEN_CAN_ID, motor_id),
                 ('feedback_can_id', G2_FEEDBACK_CAN_ID, feedback_id))
    for name, register, expected in registers:
        started = time.time()
        bus.send(register_read_frame(motor_id, register), timeout=seconds)
        matched = observe(bus, capture, seconds, lambda frame: (
            frame.timestamp >= started
            and register_read_value(frame, motor_id, feedback_id, register) == expected
        ))
        if not matched:
            print(f'{interface} · {name} 기대값 0x{expected:X}과 일치하는 응답을 {seconds:g}초간 확인하지 못했습니다.')
            return 1
        print(f'{interface} · 응답 ID 0x{feedback_id:X} · {name}=0x{expected:X} 확인')
    print('G2 호환 주소 응답 2개를 확인했습니다. 장치 고유번호와 그리퍼 동작은 미검증입니다.')
    return 0


def standard_can_id(value):
    try:
        identifier = int(value, 16 if value.lower().startswith('0x') else 10)
    except ValueError as exc:
        raise argparse.ArgumentTypeError('use a decimal or 0x-prefixed CAN ID') from exc
    if not 0 <= identifier <= 0x7FF:
        raise argparse.ArgumentTypeError('standard CAN ID must be in 0..0x7FF')
    return identifier


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('interface')
    parser.add_argument('--seconds', type=float, default=5,
                        help='capture duration or timeout per register read (default: 5)')
    parser.add_argument('--query-g2', action='store_true',
                        help='verify G2 address registers with one read request per register')
    parser.add_argument('--motor-id', type=standard_can_id, help='G2 command ID for --query-g2 (default: 7)')
    parser.add_argument('--feedback-id', type=standard_can_id, help='G2 reply ID for --query-g2 (default: 0x707)')
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error('--seconds must be positive and finite')
    if not args.query_g2 and (args.motor_id is not None or args.feedback_id is not None):
        parser.error('--motor-id and --feedback-id require --query-g2')
    capture = WristCapture()

    if args.query_g2:
        motor_id = G2_MOTOR_ID if args.motor_id is None else args.motor_id
        feedback_id = G2_REPLY if args.feedback_id is None else args.feedback_id
        filters = [dict(can_id=i, can_mask=0x7FF, extended=False) for i in {ARM_STATE, feedback_id}]
        with can.Bus(interface='socketcan', channel=args.interface, ignore_config=True,
                     can_filters=filters) as bus:
            result = verify_g2(bus, capture, args.interface, motor_id, feedback_id, args.seconds)
        print(f"참고 · 조회 중 NERO 7번 관절 위치(0x2A9) {capture.counts['arm']}개")
        return result

    filters = [dict(can_id=i, can_mask=0x7FF, extended=False)
               for i in (ARM_STATE, AGX_GRIPPER_STATE, G2_REPLY, DEFAULT_RESPONSE_ID)]
    with can.Bus(interface='socketcan', channel=args.interface, ignore_config=True,
                 can_filters=filters) as bus:
        observe(bus, capture, args.seconds)
    c = capture.counts
    print(f"{args.interface} · {args.seconds:g}초 · NERO 7번 관절 위치(0x2A9) {c['arm']}개")
    print(f"AgileX 말단 피드백(0x2A8) {c['agx']}개")
    for unit, (low, high) in capture.agx_range.items():
        print(f'  최솟값 {low:.3f} {unit} · 최댓값 {high:.3f} {unit}')
    print(f"직접 G2 응답 후보 {c['direct']}개 · 터널 조각 {c['fragments']}개 · 터널 내부 G2 응답 후보 {c['tunneled']}개")
    for route, sample in capture.samples.items():
        print(f'{route} 0x707 · {sample}')


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (can.CanError, OSError) as error:
        sys.exit(str(error))
