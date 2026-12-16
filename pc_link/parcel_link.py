#!/usr/bin/env python3
"""ROS 2 parcel snapshots and durable receipts. This program has no motion interface."""
import argparse
import math
import os
from pathlib import Path
import socket
import sqlite3
import sys
import tempfile
import time

from grid_adapter import snapshot
from inspection_result import open_results, read_results, result, save_result, validate_result
from parcel_store import MAX_BYTES, check, decode, encode, history, ip, open_store, sha, store, validate

BAD_DATA = (ValueError, TypeError, KeyError, OverflowError, IndexError, RecursionError, AttributeError)
DEFAULT_DB = Path.home() / "palletizing_data" / "inbox.sqlite3"


def configure(local, peer, domain, profile):
    check(0 <= domain <= 101, "domain must be between 0 and 101")
    peers = (peer,) if isinstance(peer, str) else tuple(peer)
    check(peers and all(ip(p) == p for p in peers), "invalid peer addresses")
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
        udp.bind((local, 0))
    for key in ("ROS_DISCOVERY_SERVER", "ROS_STATIC_PEERS", "ROS_LOCALHOST_ONLY",
                "ROS_AUTOMATIC_DISCOVERY_RANGE", "RMW_FASTRTPS_USE_QOS_FROM_XML"):
        os.environ.pop(key, None)
    # Do not discover by multicast or silently use a shared-memory path.
    def locator(address):
        return f"<locator><udpv4><address>{address}</address></udpv4></locator>"

    profile.write_text(f"""<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>parcel_udp</transport_id><type>UDPv4</type>
      <interfaceWhiteList><address>{local}</address></interfaceWhiteList>
    </transport_descriptor>
  </transport_descriptors>
  <participant profile_name="parcel" is_default_profile="true">
    <rtps>
      <defaultUnicastLocatorList>{locator(local)}</defaultUnicastLocatorList>
      <builtin>
        <metatrafficUnicastLocatorList>{locator(local)}</metatrafficUnicastLocatorList>
        <initialPeersList>{''.join(locator(p) for p in peers)}</initialPeersList>
      </builtin>
      <userTransports><transport_id>parcel_udp</transport_id></userTransports>
      <useBuiltinTransports>false</useBuiltinTransports>
    </rtps>
  </participant>
</profiles>""", encoding="utf-8")
    os.environ.update(ROS_DOMAIN_ID=str(domain), RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
                      FASTRTPS_DEFAULT_PROFILES_FILE=str(profile),
                      FASTDDS_DEFAULT_PROFILES_FILE=str(profile), SKIP_DEFAULT_XML="1",
                      ROS_AUTOMATIC_DISCOVERY_RANGE="SYSTEM_DEFAULT")


def topic(source, dest, panda=False):
    channel = "inspection_v1" if panda else "data_v1"
    return f"/parcel/{channel}/from_" + source.replace(".", "_") + "/to_" + dest.replace(".", "_")


def receive(args, node, msg_type, qos, ros):
    prefix = topic(args.peer_ip, args.local_ip, args.panda)
    publisher = node.create_publisher(msg_type, prefix + "/receipt", qos)
    db = open_results(args.db) if args.panda else open_store(args.db)

    def on_message(msg):
        if len(msg.data) > MAX_BYTES:
            return
        try:
            packet = decode(msg.data)
            if not isinstance(packet, dict) or packet.get("from_ip") != args.peer_ip or (
                    packet.get("to_ip") != args.local_ip):
                return
            code = save_result(db, packet) if args.panda else store(db, packet)
        except BAD_DATA as exc:
            print("Invalid snapshot:", exc, file=sys.stderr, flush=True)
            code = "invalid"
        except sqlite3.Error as exc:
            print("Database error:", exc, file=sys.stderr, flush=True)
            code = "storage_error"
        receipt = {"sha256": sha(msg.data), "status": code}
        publisher.publish(msg_type(data=encode(receipt)))
        if code in ("stored", "duplicate"):
            event = dict(receipt, batch=packet["batch"], revision=packet["revision"],
                         ids=[row["id"] for row in packet["objects"]])
            if args.panda:
                event["object"] = packet["objects"][0]
            print(encode(event), flush=True)

    try:
        node.create_subscription(msg_type, prefix + "/snapshot", on_message, qos)
        print(f"READY {prefix} domain={args.domain} db={args.db.expanduser().resolve()}", flush=True)
        ros.spin(node)
    finally:
        db.close()


class Sender:
    def __init__(self, args, node, msg_type, qos, ros, prefix=None):
        self.args, self.node, self.ros, self.msg_type = args, node, ros, msg_type
        self.digest = self.status = None
        prefix = prefix or topic(args.local_ip, args.peer_ip, args.mode == "forward")
        self.pub = node.create_publisher(msg_type, prefix + "/snapshot", qos)
        node.create_subscription(msg_type, prefix + "/receipt", self.on_receipt, qos)

    def on_receipt(self, msg):
        if len(msg.data) > 512:
            return
        try:
            reply = decode(msg.data)
            if isinstance(reply, dict) and reply.get("sha256") == self.digest and reply.get("status") in (
                    "stored", "duplicate", "conflict", "stale", "invalid", "storage_error"):
                self.status = reply["status"]
        except BAD_DATA:
            return

    def send(self, kind, objects, revision):
        args = self.args
        packet = dict(v=1, from_ip=args.local_ip, to_ip=args.peer_ip, batch=args.batch,
                      revision=revision, kind=kind, objects=objects)
        text = validate_result(packet) if kind == "inspection" else validate(packet)
        attempts = self.exchange(text)
        receipt = dict(status=self.status, sha256=self.digest, batch=args.batch,
                       revision=revision, kind=kind, count=len(objects), attempts=attempts,
                       peer=args.peer_ip)
        if kind == "inspection":
            receipt["id"] = objects[0]["id"]
        print(encode(receipt), flush=True)

    def exchange(self, text):
        args = self.args
        self.digest, self.status = sha(text), None
        message = self.msg_type(data=text)
        started = time.monotonic()
        deadline = started + args.timeout
        next_try = started
        attempts = 0
        while self.ros.ok() and not self.status:
            now = time.monotonic()
            if now >= deadline:
                raise TimeoutError(f"no matching receipt for {args.batch} (delivery unknown)")
            if now >= next_try:
                self.pub.publish(message)
                next_try = now + 0.5
                attempts += 1
            self.ros.spin_once(self.node, timeout_sec=min(0.1, deadline-now))
        check(self.status in ("stored", "duplicate"), f"no commit confirmation: {self.status}")
        return attempts


def decisions(args):
    if args.label is not None:
        yield {"label": args.label, "status": "confirmed"}
    elif args.decision == "-":
        for line in sys.stdin:
            if line.strip():
                yield decode(line)
    else:
        data = decode(Path(args.decision).read_text(encoding="utf-8"))
        yield from data if isinstance(data, list) else [data]


def publish(args, sender):
    if args.mode == "forward":
        sent = 0
        for decision in decisions(args):
            if isinstance(decision, dict) and decision.get("status") in ("hold", "retry"):
                print("Skipped unconfirmed result:", decision.get("id", args.id),
                      file=sys.stderr, flush=True)
                continue
            obj = result(args, decision)
            sender.send("inspection", [obj], args.revision)
            sent += 1
        check(sent, "no confirmed inspection results to send")
        return
    if args.mode == "watch":
        # The live display prints unchanged frozen rows with a new colour timestamp.
        # A successful receipt only belongs to the original four confirmations.
        last = None
        for line in sys.stdin:
            if not line.lstrip().startswith("{"):
                continue
            grid = decode(line)
            if not isinstance(grid, dict) or "zones" not in grid:
                continue
            if len(grid["zones"]) != 4 or any(r.get("locked") is not True for r in grid["zones"]):
                continue
            objects = snapshot(grid)
            if objects == last:
                continue
            revision = max(row["observation"]["confirmed_ns"] for row in objects)
            sender.send("grid", objects, revision)
            last = objects
        check(last is not None, "no complete frozen grid received")
        return

    source = args.file or args.grid or args.replay
    text = sys.stdin.read() if source == "-" else Path(source).read_text(encoding="utf-8")
    data = decode(text)
    if args.file:
        sender.send("manual", data if isinstance(data, list) else [data], args.revision)
    else:
        replay = bool(args.replay)
        sender.send("replay" if replay else "grid", snapshot(data, replay), args.revision)


def parse(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="mode", required=True)
    for name in ("receive", "send", "watch", "forward", "show"):
        sub = commands.add_parser(name)
        if name in ("receive", "show", "forward"):
            sub.add_argument("--db", type=Path, help="SQLite path (forward reads the supply inbox)")
        if name in ("receive", "show"):
            sub.add_argument("--panda", action="store_true", help="use the inspected results channel")
        if name == "show":
            sub.add_argument("--all-revisions", action="store_true", help="include old Panda results")
        if name != "show":
            sub.add_argument("--local-ip", type=ip, default="127.0.0.1", help="own interface IPv4")
            sub.add_argument("--peer-ip", type=ip, default="127.0.0.1", help="other PC IPv4")
            sub.add_argument("--domain", type=int, default=49)
        if name != "receive":
            sub.add_argument("--batch", required=name != "show")
        if name in ("send", "watch", "forward"):
            sub.add_argument("--timeout", type=float, default=10)
        if name in ("send", "forward"):
            sub.add_argument("--revision", type=int, default=1)
        if name == "forward":
            sub.add_argument("--id", help="ID in the supply batch")
            sub.add_argument("--source-ip", type=ip, help="select the original NERO IP")
            sub.add_argument("--source-revision", type=int, help="pin the received supply snapshot")
            sub.add_argument("--plate", type=int, choices=(1, 2, 3))
            group = sub.add_mutually_exclusive_group(required=True)
            group.add_argument("--label", help="manually confirmed N, H or F (requires --id)")
            group.add_argument("--decision", help="confirmed decision JSON file or '-' for JSON lines")
        if name == "send":
            group = sub.add_mutually_exclusive_group(required=True)
            group.add_argument("--file", help="one ObjectData JSON object or list, '-' for stdin")
            group.add_argument("--grid", help="one frozen supply_grid JSON")
            group.add_argument("--replay", help="recorded four-zone JSON, marked replay")
    args = parser.parse_args(argv)
    if hasattr(args, "db") and args.db is None:
        args.db = DEFAULT_DB.with_name("panda.sqlite3") if getattr(args, "panda", False) else DEFAULT_DB
    if args.mode == "show" and args.all_revisions and not args.panda:
        parser.error("--all-revisions requires --panda")
    if args.mode == "forward" and args.label is not None and not args.id:
        parser.error("--label requires --id")
    if hasattr(args, "timeout"):
        check(math.isfinite(args.timeout) and args.timeout > 0, "invalid timeout")
    if args.mode != "show":
        check(args.local_ip.startswith("127.") == args.peer_ip.startswith("127."),
              "specify both --local-ip and --peer-ip for LAN")
    return args


def main(argv=None):
    args = parse(argv)
    if args.mode == "show":
        rows = (read_results(args.db, args.batch, args.all_revisions) if args.panda
                else history(args.db, args.batch))
        for line in rows:
            print(encode(line))
        return
    with tempfile.TemporaryDirectory(prefix="parcel-link-") as tmp:
        configure(args.local_ip, args.peer_ip, args.domain, Path(tmp) / "udp.xml")
        import rclpy
        from rclpy.executors import ExternalShutdownException
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from std_msgs.msg import String

        qos = QoSProfile(depth=16, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        rclpy.init(args=[])
        try:
            node = rclpy.create_node(f"parcel_link_{args.mode}_{os.getpid()}", enable_rosout=False)
            try:
                if args.mode == "receive":
                    receive(args, node, String, qos, rclpy)
                else:
                    publish(args, Sender(args, node, String, qos, rclpy))
            except ExternalShutdownException:
                if args.mode != "receive":
                    raise RuntimeError("sender stopped without receipt")
            finally:
                node.destroy_node()
        finally:
            rclpy.try_shutdown()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(130)
    except (ImportError, RuntimeError, OSError, sqlite3.Error, *BAD_DATA) as exc:
        print(f"FAIL: {exc}", file=sys.stderr)
        sys.exit(1)
