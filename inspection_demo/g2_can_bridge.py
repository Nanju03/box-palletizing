"""Translate the stock AIRBOT G2 SDK's CAN addresses on a dedicated G2 bus."""

import argparse
from contextlib import ExitStack
import errno
import json
import math
import signal
import socket
import struct
import subprocess
import sys
import threading
import time

import can


SDK_MOTOR_ID = 7
SDK_FEEDBACK_ID = 0x707
PARAMETER_ID = 0x7FF
PVT_OFFSET = 0x300
READ = 0x33
WRITE = 0x55
MST_ID = 7
ESC_ID = 8
MODE = 10
PVT_MODE = (4).to_bytes(4, 'little')
PING = bytes.fromhex('0700cc00')
ENABLE = bytes.fromhex('fffffffffffffffc')
DISABLE = bytes.fromhex('fffffffffffffffd')
# AIRBOT 0.2.9.2 queries its complete DM parameter table at initialization.
SDK_READ_REGISTERS = (set(range(0x24)) - {0x0F}) | set(range(0x32, 0x38)) | {0x50, 0x51}
NERO_IDS = (set(range(0x251, 0x258)) | set(range(0x261, 0x268)) |
            set(range(0x2A1, 0x2AA)) | {0x711, 0x712})
FEEDBACK_TIMEOUT = 0.5
SDK_REQUEST_MAX_AGE = 0.25


class NeroBusError(RuntimeError):
    """A NERO frame appeared on the interface selected for the G2."""


def validate_ids(motor_id, feedback_id):
    if not 1 <= motor_id <= 15:
        raise ValueError('G2 motor ID must be 1–15.')
    if (not 0 < feedback_id < PARAMETER_ID
            or feedback_id in range(1, 16)
            or feedback_id in range(PVT_OFFSET + 1, PVT_OFFSET + 16)
            or feedback_id in NERO_IDS):
        raise ValueError('G2 feedback ID must be an unused standard CAN ID distinct from request and NERO IDs.')


def standard_data(frame, *, require_rx=True):
    return (frame is not None and (frame.is_rx or not require_rx) and not frame.is_extended_id
            and not frame.is_fd and not frame.is_remote_frame and not frame.is_error_frame
            and frame.dlc == len(frame.data))


def frame_at(identifier, payload):
    return can.Message(arbitration_id=identifier, data=payload, is_extended_id=False, check=True)


def _address(motor_id):
    return motor_id.to_bytes(2, 'little')


def translate_request(frame, motor_id):
    """Return (operation, frame) for a supported SDK request, or None."""
    # SocketCAN reports messages from other local sockets on vcan as TX.
    if not standard_data(frame, require_rx=False):
        return None
    identifier = frame.arbitration_id
    data = bytes(frame.data)
    address = _address(motor_id)
    if identifier == SDK_MOTOR_ID:
        if data == PING:
            return 'ping', frame_at(motor_id, address + PING[2:])
        if data in (ENABLE, DISABLE):
            return ('enable' if data == ENABLE else 'disable'), frame_at(motor_id, data)
    if identifier == PVT_OFFSET + SDK_MOTOR_ID and len(data) == 8:
        if math.isfinite(struct.unpack_from('<f', data)[0]):
            return 'pvt', frame_at(PVT_OFFSET + motor_id, data)
    if (identifier == PARAMETER_ID and len(data) in (4, 8)
            and data[:2] == _address(SDK_MOTOR_ID)):
        opcode, register = data[2:4]
        if opcode == READ and register in SDK_READ_REGISTERS and not any(data[4:]):
            return 'read', frame_at(PARAMETER_ID, address + data[2:])
        if opcode == WRITE and register == MODE and data[4:] == PVT_MODE:
            return 'mode', frame_at(PARAMETER_ID, address + data[2:])
    return None


def translate_reply(frame, motor_id, feedback_id):
    """Return (operation, frame) for a recognized physical reply, or None."""
    if not standard_data(frame) or frame.arbitration_id != feedback_id or frame.dlc != 8:
        return None
    data = bytes(frame.data)
    if data[:2] == _address(motor_id) and data[2] in (READ, WRITE, 0xAA):
        opcode, register = data[2:4]
        if opcode == WRITE and register == MODE and data[4:] == PVT_MODE:
            return 'mode', frame_at(SDK_FEEDBACK_ID, _address(SDK_MOTOR_ID) + data[2:])
        if opcode != READ or register not in SDK_READ_REGISTERS:
            return None
        value = int.from_bytes(data[4:], 'little')
        if register == MST_ID:
            if value != feedback_id:
                return None
            value = SDK_FEEDBACK_ID
        elif register == ESC_ID:
            if value != motor_id:
                return None
            value = SDK_MOTOR_ID
        return 'read', frame_at(SDK_FEEDBACK_ID, _address(SDK_MOTOR_ID) + data[2:4] + value.to_bytes(4, 'little'))
    if data[0] & 0x0F == motor_id:
        # The high nibble is motor status, not part of the ID.
        status = data[0] & 0xF0
        return 'state', frame_at(SDK_FEEDBACK_ID, bytes((status | SDK_MOTOR_ID,)) + data[1:])
    return None


def _reject_nero(frame):
    if standard_data(frame) and frame.arbitration_id in NERO_IDS:
        raise NeroBusError(f'NERO frame 0x{frame.arbitration_id:03X} on the G2 interface. Use a dedicated G2 CAN bus.')


def _observe(bus, duration):
    deadline = time.monotonic() + duration
    while (remaining := deadline - time.monotonic()) > 0:
        _reject_nero(bus.recv(timeout=remaining))


def verify_g2(bus, motor_id, feedback_id):
    """Probe the dedicated physical bus. Return the confirmed current DM mode."""
    from wrist_can_check import register_read_frame, register_read_value

    validate_ids(motor_id, feedback_id)
    # NERO continuously reports at high rate even with no host command.
    _observe(bus, 0.35)
    observed = {}
    for register, expected in ((ESC_ID, motor_id), (MST_ID, feedback_id), (MODE, None)):
        sent_at = time.time()
        bus.send(register_read_frame(motor_id, register), timeout=0.05)
        deadline = time.monotonic() + 0.35
        while (remaining := deadline - time.monotonic()) > 0:
            response = bus.recv(timeout=remaining)
            if response is None:
                break
            _reject_nero(response)
            if response.timestamp < sent_at:
                continue
            value = register_read_value(response, motor_id, feedback_id, register)
            if value is not None:
                observed[register] = value
                break
        if register not in observed:
            raise RuntimeError(f'No G2 register 0x{register:02X} reply at 0x{feedback_id:03X}.')
        if expected is not None and observed[register] != expected:
            raise RuntimeError(f'G2 register 0x{register:02X} returned 0x{observed[register]:X}, expected 0x{expected:X}.')
    if observed[MODE] not in (1, 2, 3, 4):
        raise RuntimeError(f'Unsupported G2 control mode {observed[MODE]}.')
    return observed[MODE]


def _require_link(interface, kind):
    result = subprocess.run(['ip', '-j', '-details', 'link', 'show', 'dev', interface],
                            capture_output=True, text=True)
    if result.returncode:
        raise ValueError(f'CAN interface {interface} was not found.')
    link, = json.loads(result.stdout)
    info = link.get('linkinfo', {})
    expected = ('can', 'vxcan') if kind == 'can' else (kind,)
    actual = info.get('info_kind')
    if actual not in expected or 'UP' not in link.get('flags', ()):
        raise ValueError(f'{interface} must be an up {" or ".join(expected)} interface.')
    if actual == 'can':
        details = info.get('info_data', {})
        if (link.get('mtu') != 16 or details.get('bittiming', {}).get('bitrate') != 1000000
                or details.get('state') in ('BUS-OFF', 'STOPPED')
                or set(details.get('ctrlmode', ())) & {'LOOPBACK', 'LISTEN-ONLY'}):
            raise ValueError(f'{interface} must be an active 1 Mbit/s classic CAN link.')


def _own_interface(stack, interface):
    index = socket.if_nametoindex(interface)
    guard = stack.enter_context(socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM))
    try:
        # Linux abstract sockets are scoped to the network namespace. Bind
        # by index so changing an interface name cannot evade ownership.
        guard.bind(f'\0box-palletizing-g2-can-{index}')
    except OSError as error:
        if error.errno == errno.EADDRINUSE:
            raise RuntimeError(f'Another G2 bridge already owns {interface}.') from error
        raise


class Bridge:
    def __init__(self, physical, sdk, motor_id, feedback_id, mode):
        self.physical = physical
        self.sdk = sdk
        self.motor_id = motor_id
        self.feedback_id = feedback_id
        self.mode = mode
        self.feedback_at = None
        self.command_at = None
        self.enable_by = None
        self.disable_sent_at = None
        self.enabled = False
        self.disable_pending = False
        self.blocked = False
        self.pending_registers = {}

    def _send_physical(self, frame):
        self.physical.send(frame, timeout=0.05)

    def input(self, frame, stopping):
        translated = translate_request(frame, self.motor_id)
        if translated is None:
            return
        operation, outgoing = translated
        age = time.time() - frame.timestamp
        if operation != 'disable' and not 0 <= age <= SDK_REQUEST_MAX_AGE:
            return
        if operation == 'enable':
            if self.enabled:
                return
            # A mode acknowledgement can be queued behind the SDK's own
            # enable frame. Drain physical replies before deciding.
            deadline = time.monotonic() + 0.35
            while self.mode is None and not stopping.is_set() and (remaining := deadline - time.monotonic()) > 0:
                self.output(self.physical.recv(timeout=min(remaining, 0.05)))
            if stopping.is_set():
                return
            now = time.monotonic()
            if self.mode != 4 or not self.fresh(now) or time.time() - frame.timestamp > SDK_REQUEST_MAX_AGE:
                raise RuntimeError('G2 enable blocked while PVT mode or recent feedback is unconfirmed.')
            # Remember the attempt first. A queued frame can reach a device
            # even if the sender reports an error.
            self.enabled = self.disable_pending = True
            self.command_at = now
            self.enable_by = now + FEEDBACK_TIMEOUT
            self.disable_sent_at = None
        elif operation == 'disable':
            self.enabled = False
            self.disable_sent_at = time.time()
        elif operation == 'pvt':
            now = time.monotonic()
            if not self.enabled or not self.fresh(now):
                return
            self.command_at = now - age
        elif operation in ('read', 'mode'):
            self.pending_registers[tuple(outgoing.data[2:4])] = time.monotonic() + 0.6, time.time()
            if operation == 'mode':
                self.mode = None
        self._send_physical(outgoing)

    def fresh(self, now):
        return self.feedback_at is not None and now - self.feedback_at <= FEEDBACK_TIMEOUT

    def output(self, frame, *, forward=True):
        try:
            _reject_nero(frame)
        except NeroBusError:
            self.blocked = True
            raise
        translated = translate_reply(frame, self.motor_id, self.feedback_id)
        if translated is None:
            return
        operation, outgoing = translated
        now = time.monotonic()
        age = time.time() - frame.timestamp
        if not 0 <= age <= FEEDBACK_TIMEOUT:
            return
        if operation in ('read', 'mode'):
            key = tuple(outgoing.data[2:4])
            deadline, sent_at = self.pending_registers.get(key, (0.0, 0.0))
            if now > deadline or frame.timestamp < sent_at:
                return
            self.pending_registers.pop(key)
            if outgoing.data[3] == MODE:
                self.mode = int.from_bytes(outgoing.data[4:], 'little')
        else:
            status = outgoing.data[0] >> 4
            self.feedback_at = now - age if status in (0, 1) else None
            if status == 1 and self.enabled:
                self.enable_by = None
            if status == 0:
                if self.enabled and self.enable_by is None:
                    raise RuntimeError('G2 stopped reporting an enabled motor during control.')
                if (not self.enabled and self.disable_sent_at is not None
                        and frame.timestamp >= self.disable_sent_at):
                    self.disable_pending = False
        if forward:
            self.sdk.send(outgoing, timeout=0.05)

    def run(self, stopping):
        try:
            while not stopping.is_set():
                self.output(self.physical.recv(timeout=0.005))
                for _ in range(8):
                    self.check_watchdog()
                    if stopping.is_set() or (outgoing := self.sdk.recv(timeout=0)) is None:
                        break
                    self.input(outgoing, stopping)
                    self.output(self.physical.recv(timeout=0))
        finally:
            if self.disable_pending and not self.blocked:
                self.disable_on_exit()

    def check_watchdog(self):
        if not self.enabled:
            return
        now = time.monotonic()
        if not self.fresh(now) or now - self.command_at > FEEDBACK_TIMEOUT:
            raise RuntimeError('G2 feedback or PVT commands stopped while enabled.')
        if self.enable_by is not None and now > self.enable_by:
            raise RuntimeError('G2 did not confirm motor enable.')

    def disable_on_exit(self):
        self.enabled = False
        try:
            self.disable_sent_at = time.time()
            self._send_physical(frame_at(self.motor_id, DISABLE))
            deadline = time.monotonic() + 0.25
            while (remaining := deadline - time.monotonic()) > 0 and self.disable_pending:
                self.output(self.physical.recv(timeout=remaining), forward=False)
        except (can.CanError, OSError, NeroBusError) as error:
            print(f'G2 stop could not be confirmed: {error}', file=sys.stderr, flush=True)
        if self.disable_pending:
            print('G2 disabled feedback was not confirmed. Check the motor at the cell.', file=sys.stderr, flush=True)


def serve(physical_interface, sdk_interface, motor_id, feedback_id, *, stopping=None):
    validate_ids(motor_id, feedback_id)
    if physical_interface == sdk_interface:
        raise ValueError('G2 device CAN and SDK vcan interfaces must be distinct.')
    _require_link(physical_interface, 'can')
    _require_link(sdk_interface, 'vcan')
    stopping = stopping if stopping is not None else threading.Event()
    physical_filters = [dict(can_id=i, can_mask=0x7FF, extended=False) for i in NERO_IDS | {feedback_id}]
    sdk_filters = [dict(can_id=i, can_mask=0x7FF, extended=False)
                   for i in (SDK_MOTOR_ID, PVT_OFFSET + SDK_MOTOR_ID, PARAMETER_ID)]
    with ExitStack() as stack:
        _own_interface(stack, physical_interface)
        _own_interface(stack, sdk_interface)
        physical = stack.enter_context(can.Bus(interface='socketcan', channel=physical_interface,
                                               ignore_config=True, can_filters=physical_filters,
                                               receive_own_messages=False))
        mode = verify_g2(physical, motor_id, feedback_id)
        sdk = stack.enter_context(can.Bus(interface='socketcan', channel=sdk_interface,
                                         ignore_config=True, can_filters=sdk_filters,
                                         receive_own_messages=False))
        if stopping.is_set():
            return
        print(f'G2 verified on {physical_interface} · ID {motor_id} / 0x{feedback_id:03X}; SDK on {sdk_interface}.',
              flush=True)
        print('G2_BRIDGE_READY', flush=True)
        Bridge(physical, sdk, motor_id, feedback_id, mode).run(stopping)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('physical_can')
    parser.add_argument('sdk_vcan')
    parser.add_argument('--motor-id', type=lambda value: int(value, 0), required=True)
    parser.add_argument('--feedback-id', type=lambda value: int(value, 0), required=True)
    args = parser.parse_args()
    stopping = threading.Event()

    def stop(_number, _frame):
        stopping.set()

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    try:
        serve(args.physical_can, args.sdk_vcan, args.motor_id, args.feedback_id,
              stopping=stopping)
    except (ValueError, RuntimeError, OSError, can.CanError) as error:
        parser.exit(1, f'G2 CAN bridge: {error}\n')


if __name__ == '__main__':
    main()
