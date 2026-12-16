"""One G2 effort decision per close/release. No state estimator during transport."""

import math
from statistics import median


def reference(cfg, event):
    """Use only labelled measurements. Do not extrapolate past the observed ranges."""
    if event not in ('grip', 'release'):
        raise ValueError('G2 부하 판정은 grip 또는 release에만 사용합니다.')
    config = cfg.get('g2_effort')
    if not isinstance(config, dict) or type(config.get('samples_per_event')) is not int or config['samples_per_event'] <= 0:
        raise ValueError('field_setup.yaml의 g2_effort.samples_per_event와 실측 기준을 먼저 입력하세요.')
    group = config.get(event)
    if not isinstance(group, dict) or set(group) - {'held', 'empty'}:
        raise ValueError(f'G2 {event} 부하 기준의 항목을 확인하세요.')
    ranges = {}
    for label in ('empty', 'held'):
        samples = group.get(label)
        # Do not deliberately jam a gripper to collect a failed-release reference.
        if samples is None and event == 'release' and label == 'held':
            continue
        if not isinstance(samples, list) or not samples or not all(
                type(x) in (float, int) and math.isfinite(x) for x in samples):
            raise ValueError(f'G2 {event}.{label}의 실측 부하 중앙값 목록이 필요합니다.')
        ranges[label] = (min(samples), max(samples))
    if len(ranges) == 2:
        a, b = ranges.values()
        if max(a[0], b[0]) <= min(a[1], b[1]):
            raise ValueError(f'G2 {event} 실측 부하 구간이 겹쳐 파지 여부를 구별할 수 없습니다.')
    return config['samples_per_event'], ranges


class EffortWindow:
    """A bounded sample window after the last setpoint was actually sent."""

    def __init__(self, count):
        if type(count) is not int or count <= 0:
            raise ValueError('측정 개수는 양의 정수여야 합니다.')
        self.count = count
        self.sent_ns = self.last_ns = None
        self.samples = []

    def feed(self, sent_ns, stamp_ns, effort):
        if self.sent_ns is None:
            self.sent_ns = self.last_ns = sent_ns
        elif self.sent_ns != sent_ns:
            raise RuntimeError('부하 표본 수집 중 다른 G2 명령이 전송됐습니다.')
        if stamp_ns <= self.last_ns or len(self.samples) == self.count:
            return None
        if len(effort) != 1 or not math.isfinite(effort[0]):
            raise RuntimeError('G2 부하 판정 불가 · 새 피드백의 effort가 없거나 잘못됐습니다.')
        self.last_ns = stamp_ns
        self.samples.append(effort[0])
        if len(self.samples) == self.count:
            return median(self.samples)
        return None


def check_effort(event, score, ranges):
    state = next((label for label, (lo, hi) in ranges.items() if lo <= score <= hi), None)
    action, expected = {'grip': ('잡기', 'held'), 'release': ('놓기', 'empty')}[event]
    result = {'held': '잡힘', 'empty': '빈손', None: '판정 불가'}[state]
    print(f'G2 {action} · 부하 중앙값 {score:+.6g} · {result}', flush=True)
    if state != expected:
        raise RuntimeError(f'G2 {action} 조건 미충족 · {result}. 현장 확인 전 다음 동작을 중지합니다.')


def record():
    """Read the next completed ramp and fresh feedback, without publishing commands."""
    import argparse
    import json
    import time
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Bool
    from field_runtime import G2, G2_SENT, fresh

    parser = argparse.ArgumentParser(description='다음 G2 최종 명령 전송 뒤의 부하 표본만 읽습니다. 제어 명령은 보내지 않습니다.')
    parser.add_argument('--count', required=True, type=int, help='동작 한 번에 읽을 서로 다른 피드백 수')
    window = EffortWindow(parser.parse_args().count)
    rclpy.init(args=[])
    node = Node('g2_effort_reader')
    latest = {}
    try:
        node.create_subscription(JointState, G2_SENT, lambda m: latest.update(sent=m), 1)
        node.create_subscription(JointState, G2, lambda m: latest.update(state=m), qos_profile_sensor_data)
        node.create_subscription(Bool, '/airbot/gripper/enabled',
                                 lambda m: latest.update(active=m.data, received=time.monotonic()), 1)
        since = node.get_clock().now().nanoseconds
        print('읽기 전용 · 다음 G2 최종 명령 대기 중. 종료는 Ctrl+C', flush=True)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.03)
            if 'sent' not in latest:
                continue
            sent = latest['sent']
            sent_ns = Time.from_msg(sent.header.stamp).nanoseconds
            if sent_ns <= since:
                continue
            msg = latest.get('state')
            if (not latest.get('active') or time.monotonic()-latest['received'] > .25
                    or not fresh(node, msg, .1) or msg.name != ['g2_joint']
                    or sent.name != msg.name or len(sent.position) != 1):
                raise RuntimeError('G2 전송 시점에 유효한 실시간 피드백을 확인하지 못했습니다.')
            score = window.feed(sent_ns, Time.from_msg(msg.header.stamp).nanoseconds, msg.effort)
            if score is not None:
                print(json.dumps(dict(sent_ns=sent_ns, command_m=sent.position[0], samples=window.samples,
                                      median=score), allow_nan=False), flush=True)
                return
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    record()
