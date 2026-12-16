"""Check parcel transfers with the selected buffer in a private, planning-only MoveIt instance."""

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

from build_cell import (
    BOTTOM_SCAN,
    BUFFER_LAYOUTS,
    INDEPENDENT_PAD_LAYOUTS,
    INSPECTION_SURFACE_Z,
    PALLET_XY,
    ROOT,
    SLOT_ANGLES,
    SLOT_RADIUS,
    SUPPLY_XY,
    TURNTABLE_XY,
    load_cell,
)
from demo_moveit import demo_description, planning_parameters
from demo_planning import Parcel, Planner, initial_joints
from pallet_order import CATALOG, HANDOFF, buffer_sites, size


def serve(layout):
    from launch import LaunchDescription, LaunchService
    from launch_ros.actions import Node

    desc = demo_description(
        ET.tostring(load_cell(buffer_layout=layout).getroot(), encoding="unicode")
    )
    ns = os.environ["PARCEL_CHECK_NS"]
    nodes = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            namespace=ns,
            parameters=[{"robot_description": desc}],
        ),
        Node(
            package="joint_state_publisher",
            executable="joint_state_publisher",
            namespace=ns,
            arguments=[str(ROOT / "palletizing_cell.urdf")],
            parameters=[{"zeros": initial_joints()}],
        ),
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            namespace=ns,
            parameters=[planning_parameters(desc)],
            additional_env={"LD_PRELOAD": "libmoveit_move_group_default_capabilities.so"},
        ),
    ]
    service = LaunchService(argv=[])
    service.include_launch_description(LaunchDescription(nodes))
    sys.exit(service.run())


def part(kind, ident=None):
    w, d, h = np.array(size(kind, 0)) * 0.001
    width = w if kind.startswith("H") else min(w, d)
    return Parcel(ident or kind, "N", (w, d, h), h / 2, width)


def poses(p):
    return np.array([p.x, p.y, p.z]) * 0.001


def trials(planner, deadline, layout):
    joint = initial_joints()
    sites = buffer_sites(layout)
    angle = math.radians(135)
    pallet = np.r_[PALLET_XY, 0.040]
    handoff = poses(HANDOFF)

    def station(i):
        a = SLOT_ANGLES[i]
        return np.r_[
            np.array(TURNTABLE_XY) + SLOT_RADIUS * np.array([math.cos(a), math.sin(a)]),
            INSPECTION_SURFACE_Z,
        ]

    inlet, scan = station(0), station(1)

    def timeout(*_):
        raise TimeoutError("planning budget elapsed")

    signal.signal(signal.SIGALRM, timeout)

    def check(arm, kind, direction, slot, src, dst, yaw, goal, others):
        item = part(kind)
        begin = time.monotonic()
        result = {
            "arm": arm,
            "kind": kind,
            "direction": direction,
            "slot": slot,
            "other_objects": len(others),
        }
        bottom = arm == "nero" and layout in INDEPENDENT_PAD_LAYOUTS
        signal.setitimer(signal.ITIMER_REAL, deadline)
        try:
            approach, down, path, lift, back, tool_yaw, end_yaw = planner.transfer(
                arm, joint, item, src, dst, yaw, others, goal, scan_bottom=bottom
            )
            result.update(
                planned=True,
                carry_waypoints=len(path),
                end_yaw_deg=round(math.degrees(end_yaw) % 360, 2),
                finger_joint_mm=round(planner.grasp_travel(arm, item.jaw_width) * 1000, 2),
            )
            if bottom:
                nero = planner.arms["nero"]
                target = np.asarray(BOTTOM_SCAN) + [0, 0, item.grasp_height]
                errors = [np.linalg.norm(nero.tcp_position(q) - target) for q in path]
                hold = int(np.argmin(errors))
                result["scan_tcp_error_mm"] = round(float(errors[hold]) * 1000, 3)
                if errors[hold] > 0.0003:
                    raise RuntimeError("No waypoint at the inspection pose")
                result["scan_joints_rad"] = list(path[hold])
                result["grasp_height_m"] = item.grasp_height
                result["item_in_tcp_yaw_rad"] = tool_yaw - yaw
        except (TimeoutError, RuntimeError) as exc:
            result.update(planned=False, reason=str(exc))
        finally:
            signal.setitimer(signal.ITIMER_REAL, 0)
        result["planning_seconds"] = round(time.monotonic() - begin, 2)
        print(arm, kind, direction, slot, result["planned"], result.get("reason", ""), flush=True)
        return result

    results = []
    for kind in (CATALOG if layout in INDEPENDENT_PAD_LAYOUTS else ("C4", "C3", "H3")):
        others = [(part("C1", "C1_scan"), scan, 0.0), (part("B1", "B1_handoff"), handoff, angle)]
        results.append(
            check(
                "nero",
                kind,
                "supply_to_inlet",
                None,
                np.r_[SUPPLY_XY, 0.010],
                inlet,
                math.radians(-80),
                None,
                others,
            )
        )
    for index, pos in sites.items():
        others = [
            (part("C3", f"C3_buffer_{i}"), poses(loc), 0.0) for i, loc in sites.items() if i != index
        ]
        others.extend(((part("H1", "H1_inlet"), inlet, 0.0), (part("B3", "B3_scan"), scan, 0.0)))
        for kind in ("B1", "B6"):
            results.append(
                check(
                    "panda", kind, "handoff_to_buffer", index, handoff, poses(pos), angle, math.pi, others
                )
            )
            results.append(
                check(
                    "panda", kind, "buffer_to_pallet", index, poses(pos), pallet, math.pi, angle, others
                )
            )
    return results


def run(path, seconds, layout):
    import rclpy

    # Only this process group and its local planning client share the chosen domain.
    os.environ.update(ROS_DOMAIN_ID="97", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", ROS_STATIC_PEERS="")
    os.environ.pop("ROS_LOCALHOST_ONLY", None)
    with tempfile.TemporaryDirectory(prefix="parcel_moveit_") as folder:
        ns = f"parcel_route_check_{os.getpid()}"
        env = {**os.environ, "ROS_LOG_DIR": folder, "PARCEL_CHECK_NS": ns}
        with open(Path(folder) / "server.log", "w+") as log:
            child = subprocess.Popen(
                [sys.executable, "-B", str(Path(__file__).resolve()), "--server", "--buffer-layout", layout],
                env=env,
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            rclpy.init(args=[])
            node = rclpy.create_node("compact_route_check", namespace="/" + ns)
            try:
                planner = Planner(node, np.random.default_rng(20261203), buffer_layout=layout)
                cases = trials(planner, seconds, layout)
            finally:
                node.destroy_node()
                rclpy.try_shutdown()
                if child.poll() is None:
                    os.killpg(child.pid, signal.SIGINT)
                    try:
                        child.wait(8)
                    except subprocess.TimeoutExpired:
                        os.killpg(child.pid, signal.SIGTERM)
                        child.wait(6)
        result = {
            "buffer_layout": layout,
            "slot_xy_mm": {i: [p.x, p.y] for i, p in buffer_sites(layout).items()},
            "target_yaw_deg": 180,
            "neighbours": f"{len(buffer_sites(layout)) - 1} cylinders (72 mm diameter x 110 mm) at all other buffer centres and two occupied carousel stations for Panda.",
            "per_transfer_budget_sec": seconds,
            "cases": cases,
        }
        if layout not in INDEPENDENT_PAD_LAYOUTS:
            result["stock_board_sizes_mm"] = [[370, 255], [250, 110]]
        path.write_text(json.dumps(result, indent=2) + "\n")
        print(path, flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--server", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--buffer-layout", choices=BUFFER_LAYOUTS, default="compact10")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--seconds", type=float, default=13)
    args = parser.parse_args()
    if args.server:
        serve(args.buffer_layout)
    else:
        filename = "buffer_routes.json" if args.buffer_layout == "compact10" else f"{args.buffer_layout}_routes.json"
        run(args.output or ROOT / filename, args.seconds, args.buffer_layout)
