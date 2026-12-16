#!/usr/bin/env python3
"""Exchange a ROS 2 diagnostic service request and status topic without device I/O."""

import argparse
import ipaddress
import json
import math
import os
from pathlib import Path
import secrets
import socket
import sys
import tempfile
import time
import uuid

NAMESPACE = "/parcel/link_smoke"
DOMAIN = "47"
MAGIC = 47
MAX_PROBE = 2**48 - 1
SUPPORTED_DISTROS = {"humble", "jazzy"}


def configure_discovery(bind_address, profile_path):
    os.environ["ROS_DOMAIN_ID"] = DOMAIN
    os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
    for setting in (
        "ROS_DISCOVERY_SERVER",
        "ROS_AUTOMATIC_DISCOVERY_RANGE",
        "ROS_STATIC_PEERS",
        "FASTRTPS_DEFAULT_PROFILES_FILE",
        "FASTDDS_DEFAULT_PROFILES_FILE",
    ):
        os.environ.pop(setting, None)
    os.environ["SKIP_DEFAULT_XML"] = "1"
    if os.environ["ROS_DISTRO"] == "jazzy":
        os.environ.pop("ROS_LOCALHOST_ONLY", None)
        os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "SUBNET" if bind_address else "LOCALHOST"
    else:
        os.environ["ROS_LOCALHOST_ONLY"] = "0" if bind_address else "1"
    if not bind_address:
        return
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
        udp.bind((str(bind_address), 0))
    profile_path.write_text(
        f"""<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>parcel_link_wired</transport_id>
      <type>UDPv4</type>
      <interfaceWhiteList><address>{bind_address}</address></interfaceWhiteList>
    </transport_descriptor>
  </transport_descriptors>
  <participant profile_name="parcel_link_wired" is_default_profile="true">
    <rtps>
      <userTransports><transport_id>parcel_link_wired</transport_id></userTransports>
      <useBuiltinTransports>false</useBuiltinTransports>
    </rtps>
  </participant>
</profiles>
""",
        encoding="utf-8",
    )
    for setting in ("FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE"):
        os.environ[setting] = str(profile_path)


def serve(node, services, messages, qos, distro, bind_address):
    session_id = str(uuid.uuid4())
    hostname = socket.gethostname()
    publisher = node.create_publisher(messages, f"{NAMESPACE}/status", qos)

    def ping(request, response):
        if request.b != MAGIC or not 0 < request.a <= MAX_PROBE:
            return response
        response.sum = request.a + MAGIC
        status = messages()
        status.data = json.dumps(
            {
                "mode": "MOCK",
                "probe_id": request.a,
                "host": hostname,
                "ros_distro": distro,
                "session_id": session_id,
            },
            sort_keys=True,
        )
        publisher.publish(status)
        print(status.data, flush=True)
        return response

    node.create_service(services, f"{NAMESPACE}/ping", ping)
    print(
        f"READY MOCK host={hostname} ros={distro} session={session_id} "
        f"bind={bind_address or 'localhost'} domain={DOMAIN}",
        flush=True,
    )


def check(rclpy, node, services, messages, qos, distro, host, timeout):
    probe_id = 1 + secrets.randbelow(MAX_PROBE)
    status = None

    def receive(message):
        nonlocal status
        try:
            payload = json.loads(message.data)
        except ValueError:
            return
        if isinstance(payload, dict) and payload.get("probe_id") == probe_id:
            status = payload

    node.create_subscription(messages, f"{NAMESPACE}/status", receive, qos)
    client = node.create_client(services, f"{NAMESPACE}/ping")
    deadline = time.monotonic() + timeout
    if not client.wait_for_service(timeout_sec=timeout):
        raise RuntimeError(f"no server at {NAMESPACE}/ping")
    request = services.Request()
    request.a = probe_id
    request.b = MAGIC
    started = time.monotonic()
    future = client.call_async(request)
    while rclpy.ok() and (not future.done() or status is None):
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            break
        rclpy.spin_once(node, timeout_sec=min(remaining, 0.2))
    if not future.done() or future.result().sum != probe_id + MAGIC:
        raise RuntimeError("missing or incorrect service response")
    if status is None:
        raise RuntimeError("missing status topic with the same probe ID")
    remote_host = status.get("host")
    if status.get("mode") != "MOCK" or status.get("ros_distro") != distro:
        raise RuntimeError(f"unexpected peer mode or distribution: {status}")
    if not remote_host or (host and remote_host.casefold() != host.casefold()):
        raise RuntimeError(f"unexpected peer hostname: {remote_host}")
    uuid.UUID(status["session_id"])
    elapsed_ms = (time.monotonic() - started) * 1000
    print(f"PASS service+topic {elapsed_ms:.1f} ms {json.dumps(status, sort_keys=True)}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("serve", "check"))
    parser.add_argument("--bind", type=ipaddress.IPv4Address, help="local wired IPv4 for LAN tests")
    parser.add_argument("--expect-host", help="expected server hostname in check mode")
    parser.add_argument("--timeout", type=float, default=10, help="total check timeout in seconds")
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout must be positive and finite")
    if args.bind and (args.bind.is_unspecified or args.bind.is_multicast):
        parser.error("--bind needs a local unicast IPv4 address")
    distro = os.getenv("ROS_DISTRO")
    if distro not in SUPPORTED_DISTROS:
        parser.error("source the Humble or Jazzy ROS 2 setup.bash first")

    try:
        with tempfile.TemporaryDirectory(prefix="parcel-link-") as directory:
            configure_discovery(args.bind, Path(directory) / "fastdds.xml")
            import rclpy
            from example_interfaces.srv import AddTwoInts
            from rclpy.executors import ExternalShutdownException
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
            from std_msgs.msg import String

            rclpy.init(args=[])
            try:
                node = rclpy.create_node(f"parcel_link_smoke_{args.mode}_{os.getpid()}")
                try:
                    qos = QoSProfile(
                        depth=8,
                        reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL,
                    )
                    if args.mode == "serve":
                        serve(node, AddTwoInts, String, qos, distro, args.bind)
                        try:
                            rclpy.spin(node)
                        except ExternalShutdownException:
                            pass
                    else:
                        check(rclpy, node, AddTwoInts, String, qos, distro, args.expect_host, args.timeout)
                finally:
                    node.destroy_node()
            finally:
                rclpy.try_shutdown()
    except KeyboardInterrupt:
        return 130
    except (ImportError, OSError, RuntimeError, ValueError) as error:
        print(f"FAIL {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
