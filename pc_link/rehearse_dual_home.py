"""Three-process synthetic startup and 22-item rehearsal on ROS 2 domain 97. No motion or hardware interfaces.

Use the same fresh --trial on three terminals. Only inspection accepts START.
Defaults to loopback and all 22 items. Use --home-only on all roles to stop at HOME_DONE. --lan selects the three addresses in stations.json.
"""
import argparse
from collections import deque
import os
from pathlib import Path
import re
import select
import sys
import tempfile
from time import monotonic, sleep
from uuid import uuid4

from dual_home import DualHome, INSPECTION, ROBOTS, READY_SIGNALS, missing_devices
from parcel_link import BAD_DATA, configure
from parcel_store import check, decode, encode, ip, sha


def log(*args):
    print("[SIM]", *args, flush=True)


class Bus:
    """One reliable publisher and subscription per peer. Bind replies to boot nonces."""
    def __init__(self, node, ros, msg, args, *, group=None, robots=ROBOTS):
        self.node, self.ros, self.msg = node, ros, msg
        self.role, self.trial, self.timeout = args.role, args.trial, args.timeout
        self.delay = args.sim_delay
        self.home_only = args.home_only
        # No device access. A missing component can be injected for setup tests.
        self.devices = {k: k != args.unavailable for k in READY_SIGNALS[self.role]}
        self.sessions = {self.role: uuid4().hex}
        self.inbox, self.pubs = deque(), {}
        self.group = group or ("dual_home" if self.home_only else "parallel22")
        base = f"/parcel/simulation/{self.group}/{args.trial}/"
        for role in robots if self.role == INSPECTION else (INSPECTION,):
            self.pubs[role] = node.create_publisher(msg, base + self.role + "_to_" + role, 16)
            node.create_subscription(msg, base + role + "_to_" + self.role,
                                     lambda m, r=role: self.inbox.append((r, m.data)), 16)

    def check_devices(self):
        missing = missing_devices(self.role, self.devices)
        check(not missing, "unavailable on " + self.role + " " + ", ".join(missing))
        return True

    def send(self, p):
        target = p["target"]
        frame = dict(to_session=self.sessions.get(target), packet=p)
        self.pubs[target].publish(self.msg(data=encode(frame)))
        if p["event"] != "HELLO":
            log("TX", p["event"], "->", target)

    def receive(self, deadline):
        check(self.ros.ok() and monotonic() < deadline, "startup timeout or shutdown")
        if not self.inbox:
            self.ros.spin_once(self.node, timeout_sec=0.05)
        if not self.inbox:
            return None
        role, raw = self.inbox.popleft()
        check(len(raw) <= 4096, "oversize simulation frame")
        frame = decode(raw)
        p = frame["packet"]
        check(p["batch"] == self.trial and p["mode"] == "test" and p["source"] == role
              and p["target"] == self.role, "wrong trial, mode or route")
        hello = p["event"] == "HELLO"
        check(frame["to_session"] == (None if hello else self.sessions[self.role]),
              "stale session")
        sid = p["sender_session"]
        check(re.fullmatch("[a-f0-9]{32}", sid) and self.sessions.setdefault(role, sid) == sid,
              "sender session changed")
        if not hello:
            log("RX", p["event"], "<-", role)
        return p


def hello(bus, role):
    return dict(mode="test", batch=bus.trial, event="HELLO", source=INSPECTION, target=role,
                sender_session=bus.sessions[INSPECTION])


def receipt(done, sid):
    return dict(mode="test", batch=done["batch"], source=done["target"], target=INSPECTION,
                event="receipt", sender_session=sid, sha256=sha(encode(done)))


def inspection(bus):
    ready, retry = {}, 0
    deadline = monotonic() + bus.timeout
    while len(ready) < 2:
        if monotonic() >= retry:
            for role in ROBOTS:
                if role not in ready:
                    bus.send(hello(bus, role))
            retry = monotonic() + .5
        p = bus.receive(deadline)
        if p:
            check(p["event"] == "APP_READY" and ready.setdefault(p["source"], p) == p,
                  "expected APP_READY")
    c = DualHome(batch=bus.trial, sessions=bus.sessions, timeout_s=bus.timeout)
    for packet in ready.values():
        c.receive(packet)
    bus.check_devices()
    log("READY · 모의 시작을 위해 START 입력 후 Enter")
    while not select.select([sys.stdin], [], [], .05)[0]:
        c.tick()
    check(sys.stdin.readline().strip() == "START", "START cancelled")
    bus.check_devices()
    pair = c.start(uuid4().hex, uuid4().hex, stopped=True,
                   robot_mode=True, parallel_paths_checked=True)
    while c.phase != "ROBOTS_HOME":
        # Send the pair back-to-back. No spin or reply wait between publications.
        for packet in pair:
            bus.send(packet)
        pair = []
        c.tick()
        p = bus.receive(c.deadline)
        if p:
            pair = c.receive(p)
    simulated = c.request_table_home(session=c.session, next_id=1, nero_clear=True,
                                     panda_clear=True, stopped=True)
    log("LOCAL simulated table HOME", simulated["request_id"])
    sleep(bus.delay)  # Synthetic elapsed time only in the optional UI demo.
    both = c.confirm_table_home(session=c.session, request_id=1, ack=True, done=True, fresh=True,
                                ready=True, detected=True, no_fault=True, repeat=False, station=0,
                                index_seq=0, where=2, stopped=True)
    expected = {}
    for packet in both:
        bus.send(packet)
        role = packet["target"]
        expected[role] = receipt(packet, bus.sessions[role])
    deadline = monotonic() + bus.timeout
    received = set()
    while len(received) < 2:
        p = bus.receive(deadline)
        if p:
            if p["event"] != "receipt":
                c.receive(p)  # only exact duplicate reports are permitted now
                continue
            check(p == expected[p["source"]], "invalid HOME_DONE receipt")
            received.add(p["source"])
    return c.run_id, c.session


def ready_packet(role, batch, sid, ready):
    return dict(v=2, mode="test", batch=batch, source=role, target=INSPECTION,
                sender_session=sid, run_id=None, session=None, index_seq=None, plate=None,
                object_id=None, event="APP_READY", event_id="app", data=dict(ready=ready, arm_clear=True))


def mock_response(p, ready):
    """Build the same synthetic robot report for a LAN or local simulated role."""
    event = p["event"]
    if event == "HELLO":
        return ready
    if event == "HOME_DONE":
        return receipt(p, ready["sender_session"])
    if event == "PREPARE":
        reply = "PREPARED"
        data = dict(ready=True, arm_clear=True, empty_hand=True, path_checked=True)
    else:
        check(event == "ROBOT_HOME_REQUEST", "unknown simulated request")
        reply = ready["source"].upper() + "_HOME_DONE"
        data = dict(home_id="h01", at_home=True, arm_clear=True, stopped=True, empty_hand=True)
    return dict(ready, run_id=p["run_id"], session=p["session"], event=reply, event_id=reply, data=data)


def peer(bus):
    role, sid = bus.role, bus.sessions[bus.role]
    deadline = monotonic() + bus.timeout
    replies = {}
    run = board = None
    events = ["PREPARE", "ROBOT_HOME_REQUEST", "HOME_DONE"]
    ready = ready_packet(role, bus.trial, sid, bus.check_devices())
    announced = False
    while events:
        p = bus.receive(deadline)
        if not p:
            continue
        event = p["event"]
        if event == "HELLO":
            check(p == hello(bus, role), "invalid discovery")
            if run is None:
                if not announced:
                    deadline = monotonic() + bus.timeout
                bus.send(ready)
                announced = True
            continue
        key = encode(p)
        if key in replies:
            bus.send(replies[key])
            continue
        check(announced and event == events[0], "startup sequence mismatch")
        if event == "PREPARE":
            run, board = p["run_id"], p["session"]
            check(all(re.fullmatch("[a-f0-9]{32}", s) for s in (run, board)), "invalid run")
            request = dict(target_count=22)
            bus.check_devices()
        elif event == "ROBOT_HOME_REQUEST":
            request = dict(home_id="h01")
        else:
            request = dict(station=0, plates=[1, 2, 3], stopped=True, request_id=1)
        expected = dict(ready, source=INSPECTION, target=role, sender_session=bus.sessions[INSPECTION],
                        run_id=run, session=board, event=event, event_id="start-" + event,
                        index_seq=0 if event == "HOME_DONE" else None, data=request)
        check(key == encode(expected), "incorrect startup request")
        if event == "ROBOT_HOME_REQUEST":
            sleep(bus.delay)
        events.pop(0)
        replies[key] = mock_response(p, ready)
        bus.send(replies[key])
        deadline = monotonic() + bus.timeout
    # In full mode the writer stays alive. The first cycle state is issued only
    # after inspection has checked both application receipts. Avoid waiting for
    # an unrelated middleware acknowledgement before subscribing to that state.
    if bus.home_only:
        from rclpy.duration import Duration
        check(bus.pubs[INSPECTION].wait_for_all_acked(Duration(seconds=2)), "receipt not acknowledged")
    return run, board


def run_cycle(bus, run, board, *, local_nero=False, on_peer_event=None):
    """Use the same validated run and board with a separate, synthetic report stream."""
    from process_signals import Trial, ROLES, NERO
    from rehearse_signals import coordinator, peer as cycle_peer, FULL_OBJECTS

    # Mock endpoints for the rehearsal, distinct from the startup sessions.
    trial = Trial(FULL_OBJECTS, run=run, board=board, batch=bus.trial, plates=(1, 2, 3),
                  sessions={role: f"trial_{role}_{run}" for role in ROLES})
    base = f"/parcel/simulation/{bus.group}/{bus.trial}/run_{run}"

    def show(event):
        name, evidence = event["event"], event["evidence"]
        seq = trial.index  # INDEX_DONE has already advanced the plate mapping.
        log("STEP", seq, name, event["object_id"] or "-", event["plate"] or "-",
            evidence.get("slot_key", "-"))
        # Display time in the optional simulation. Never infer a stop from a delay.
        if name in ("PREPARE_NEXT", "NERO_PICKED", "INPUT_READY", "SPIN_START",
                    "FEED_CLOSED", "INDEX_REQUEST", "SPIN_VERIFIED"):
            sleep(min(bus.delay, 1.) * (.55 if seq <= 2 else .12))

    args = bus.node, bus.ros, bus.msg, base, trial
    if bus.role == INSPECTION:
        coordinator(*args, on_event=show, local_nero=local_nero)
    else:
        cycle_peer(*args, bus.role, on_event=on_peer_event)
    if bus.role == NERO:
        check(trial.feed_closed and trial.feed_count == 22, "incomplete feeding")
    else:
        result = trial.summary()
        check(result["table_drained"] and trial.index == 23 and result["pallet_count"] == 22
              and result["buffer_count"] == 0, "incomplete run")
    log(bus.role, "CYCLE OK", len(trial.seen), "events")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("role", choices=(INSPECTION, *ROBOTS))
    parser.add_argument("--trial", required=True, help="same fresh name on the three terminals")
    parser.add_argument("--lan", action="store_true", help="use stations.json instead of loopback")
    parser.add_argument("--home-only", action="store_true", help="stop after simulated table home")
    parser.add_argument("--timeout", type=float, default=60, help="seconds per stage")
    parser.add_argument("--sim-delay", type=float, default=0, help="synthetic home duration in seconds")
    parser.add_argument("--unavailable", help="simulate a failed local startup component")
    a = parser.parse_args()
    check(a.unavailable is None or a.unavailable in READY_SIGNALS[a.role],
          "choose an unavailable component from " + ", ".join(READY_SIGNALS[a.role]))
    check(re.fullmatch("[A-Za-z][A-Za-z0-9_]{0,39}", a.trial), "invalid trial name")
    check(0 < a.timeout <= 3600, "invalid timeout")
    check(0 <= a.sim_delay < a.timeout, "invalid synthetic delay")
    local, others = "127.0.0.1", ["127.0.0.1"]
    if a.lan:
        config = decode(Path(__file__).with_name("stations.json").read_text(encoding="utf-8"))
        local = ip(config[a.role])
        others = [ip(config[r]) for r in (INSPECTION, *ROBOTS) if r != a.role]
        check(len({local, *others}) == 3, "three distinct addresses required")
    with tempfile.TemporaryDirectory(prefix="dual-home-sim-") as tmp:
        os.environ["ROS_LOG_DIR"] = tmp
        configure(local, others, 97, Path(tmp) / "dds.xml")
        import rclpy
        from std_msgs.msg import String

        rclpy.init(args=[])
        node = rclpy.create_node("dual_home_sim_" + a.role, enable_rosout=False,
                                 start_parameter_services=False)
        try:
            log(a.role, a.trial, local, "ROS_DOMAIN_ID=97")
            bus = Bus(node, rclpy, String, a)
            run, board = (inspection if a.role == INSPECTION else peer)(bus)
            log(a.role, "HOME_DONE OK")
            if not a.home_only:
                run_cycle(bus, run, board)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    try:
        main()
    except (*BAD_DATA, OSError, RuntimeError, KeyboardInterrupt) as exc:
        sys.exit(f"[SIM] HOLD: {exc}")
