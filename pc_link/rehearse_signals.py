"""ROS 2 simulation only. Three independent processes check every stop and transfer.

No controller, serial port, camera, stored release command or motion topic is used.
"""
import argparse
from pathlib import Path
import re
import tempfile
import time

from parcel_link import configure
from parcel_store import check, decode, encode, ip, sha
from process_signals import INSPECTION, NERO, PANDA, ROLES
from test_process_signals import demo, simulate

PEERS = (NERO, PANDA)


def coordinator(node, ros, Msg, base, t):
    pub = node.create_publisher(Msg, base + "/state", 16)
    replies = {}
    expected_digest = None

    def on_report(role, msg):
        data = decode(msg.data)
        if data["seen"] == expected_digest:
            replies[role] = data["report"]

    for name in PEERS:
        node.create_subscription(Msg, base + "/" + name,
                                 lambda msg, role=name: on_report(role, msg), 16)
    previous = None
    while True:
        state = encode(dict(seq=len(t.seen), last=previous, state=t.summary()))
        expected_digest = sha(state)
        replies.clear()
        deadline = time.monotonic() + 12
        retry = 0
        while len(replies) < len(PEERS):
            now = time.monotonic()
            check(now < deadline, "HOLD: simulation missing a peer confirmation")
            if now >= retry:
                pub.publish(Msg(data=state))
                retry = now + 0.2
            ros.spin_once(node, timeout_sec=0.05)
        if t.step is None:
            break
        event = simulate(t) if t.step.source == INSPECTION else replies[t.step.source]
        check(t.accept(event) == "accepted", "HOLD: invalid trial report")
        print(encode(dict(seq=len(t.seen), event=event, state=t.summary())), flush=True)
        previous = event


def peer(node, ros, Msg, base, t, role):
    pub = node.create_publisher(Msg, base + "/" + role, 16)
    deadline = time.monotonic() + 20
    ended = None

    def state(msg):
        nonlocal deadline, ended
        frame = decode(msg.data)
        if frame["seq"] < len(t.seen):
            return
        if frame["seq"] > len(t.seen):
            check(frame["seq"] == len(t.seen)+1 and t.accept(frame["last"])=="accepted",
                  "HOLD: previous event missing or invalid")
        check(frame["state"] == t.summary(), "HOLD: stage or occupancy mismatch")
        report = simulate(t) if t.step and t.step.source == role else None
        pub.publish(Msg(data=encode(dict(seen=sha(msg.data), report=report))))
        deadline = time.monotonic() + 12
        if t.step is None and ended is None:
            ended = time.monotonic() + 1

    node.create_subscription(Msg, base + "/state", state, 16)
    while ended is None or time.monotonic() < ended:
        check(time.monotonic() < deadline, "HOLD: coordinator unavailable")
        ros.spin_once(node, timeout_sec=0.05)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("role", choices=ROLES)
    parser.add_argument("--run", required=True, help="same fresh test name on all peers")
    parser.add_argument("--local-ip", type=ip, default="127.0.0.1")
    parser.add_argument("--peer-ip", type=ip, default="127.0.0.1",
                        help="inspection IP for both arms, NERO IP for inspection")
    args = parser.parse_args()
    check(re.fullmatch("[a-zA-Z][a-zA-Z0-9_]{0,40}", args.run), "invalid test name")
    t = demo(args.run)
    with tempfile.TemporaryDirectory(prefix="process-demo-") as tmp:
        configure(args.local_ip, args.peer_ip, 97, Path(tmp)/"dds.xml")
        import rclpy
        from std_msgs.msg import String

        rclpy.init(args=[])
        node = rclpy.create_node("trial_" + args.role, enable_rosout=False,
                                 start_parameter_services=False)
        base = "/parcel/simulation/" + args.run
        try:
            if args.role == INSPECTION:
                coordinator(node, rclpy, String, base, t)
            else:
                peer(node, rclpy, String, base, t, args.role)
            print(encode(dict(role=args.role, accepted=len(t.seen), state=t.summary(),
                              simulation=True)), flush=True)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
