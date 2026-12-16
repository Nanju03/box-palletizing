"""Animate one seeded batch through inspection, buffering and pallet placement in RViz."""

import argparse
import bisect
import json
import math
import time
from dataclasses import dataclass, replace
from itertools import chain, zip_longest

import numpy as np
import rclpy
from build_cell import (
    BOTTOM_SCAN,
    BUFFER_LAYOUTS,
    INDEX_ANGLE,
    INDEPENDENT_PAD_LAYOUTS,
    INSPECTION_SURFACE_Z,
    PALLET_XY,
    PLATE_THICKNESS,
    SLOT_ANGLES,
    SLOT_RADIUS,
    STL,
    SUPPLY_PICK_SIZE,
    SUPPLY_XY,
    TURNTABLE_XY,
)
from pallet_order import (
    buffer_sites,
    HANDOFF,
    HEIGHT_LIMIT,
    MIN_CONTACT,
    PalletExchange,
    contact,
    plan,
    size,
)
from demo_planning import (
    FINGERS,
    OPEN,
    Parcel,
    Planner,
    arm_joints,
    initial_joints,
    pose_msg,
)
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

PARTS = (
    Parcel("B3", "H", (0.072, 0.058, 0.055), 0.030, 0.058),
    Parcel("C1", "F", (0.050, 0.050, 0.080), 0.040, 0.050),
    Parcel("B6", "N", (0.060, 0.060, 0.110), 0.055, 0.060),
    Parcel("H1", "N", (0.052, 0.06005, 0.070), 0.035, 0.052),
)
COLORS = {
    "?": (0.77, 0.77, 0.73),
    "N": (0.21, 0.73, 0.61),
    "H": (0.94, 0.55, 0.19),
    "F": (0.78, 0.43, 0.77),
}


@dataclass(frozen=True)
class Location:
    frame: str
    point: tuple
    yaw: float
    roll: float = 0.0


@dataclass
class Phase:
    title: str
    names: list
    values: np.ndarray
    times: np.ndarray
    start_joints: dict
    parcels: dict
    labels: dict


def supply_points(rng, count):
    half_size = np.array(SUPPLY_PICK_SIZE) / 2
    for _ in range(100):
        points = []
        for xy in rng.uniform(-half_size, half_size, (400, 2)):
            xy += SUPPLY_XY
            if all(np.linalg.norm(xy - p[:2]) >= 0.120 for p in points):
                points.append(np.r_[xy, 0.010])
                if len(points) == count:
                    return points
    raise RuntimeError("Could not separate this batch on the supply board")


def station(number, angle=0.0):
    heading = SLOT_ANGLES[number - 1] + angle
    return np.r_[
        np.array(TURNTABLE_XY) + SLOT_RADIUS * np.array([math.cos(heading), math.sin(heading)]),
        INSPECTION_SURFACE_Z,
    ]


def carousel_stops(items):
    """At each detent, identify the inlet, inspection and handoff occupants."""
    return zip_longest(items, chain((None,), items), chain((None, None), items))


class FourParcelPolicy:
    """Only use labels already inspected. Four distinct floor sites give every parcel a fallback."""

    OFFSETS = {"B3": (-0.079, 0.046), "B6": (0.082, 0.046), "H1": (-0.048, -0.052), "C1": (0.082, -0.052)}

    def __init__(self, layout="standard8"):
        self.layout = layout
        self.buffers = buffer_sites(layout)
        self.deferred = []
        self.bases = []

    def floor(self, part):
        return np.r_[np.asarray(PALLET_XY) + self.OFFSETS[part.name], 0.040]

    def accept(self, part):
        if part.label == "F":
            order = (1, 2, 3, 4) if self.layout == "flow18" else (7, 8, 1, 2)
            slot = order[len(self.deferred)]
            self.deferred.append(part)
            p = self.buffers[slot]
            return np.array([p.x, p.y, p.z]) * 0.001, f"buffer {slot}"
        self.bases.append(part)
        return self.floor(part), "pallet"

    def finish(self):
        for part in self.deferred:
            candidates = [
                base
                for base in self.bases
                if round(1000 * (base.size[2] + part.size[2])) <= HEIGHT_LIMIT
                and contact(base.name, part.name, 0) >= MIN_CONTACT
            ]
            if candidates:
                base = min(
                    candidates, key=lambda b: (b.label != "H", -contact(b.name, part.name, 0), b.name)
                )
                self.bases.remove(base)
                yield part, self.floor(base) + [0.0, 0.0, base.size[2]], "pallet stack"
            else:
                yield part, self.floor(part), "pallet"


class Mission:
    def __init__(self, seed, labels="practice", buffer_layout="standard8"):
        self.buffer_layout = buffer_layout
        rng = np.random.default_rng(seed)
        parts = list(PARTS)
        if labels == "random":
            marks = np.random.default_rng(seed + 19).permutation([p.label for p in parts])
            parts = [replace(p, label=str(mark)) for p, mark in zip(parts, marks)]
        elif labels in ("heavy", "fragile"):
            parts = [replace(p, label="H" if labels == "heavy" else "F") for p in parts]
        self.order = [parts[i] for i in rng.permutation(len(parts))]
        self.display_parts = [(p.name, p.name, p.size[2]) for p in self.order]
        points = supply_points(rng, len(PARTS))
        self.parcels = {}
        self.world = {}
        for part, xyz in zip(self.order, points):
            yaw = math.radians(rng.uniform(-95, -65))
            self.parcels[part.name] = Location("tabletop", tuple(xyz), yaw)
            self.world[part.name] = (part, xyz, yaw)
        self.labels = {p.name: "?" for p in self.order}
        self.joints = initial_joints()
        self.phases, self.ends = [], []
        self.turns = 0

    def phase(self, title, names=(), values=None, duration=None):
        if values is None:
            values = [[], []]
        values = np.asarray(values, dtype=float)
        if duration is None:
            # Relative times interpolate every checked waypoint; this is visualization time.
            durations = np.maximum(0.0001, np.max(np.abs(np.diff(values, axis=0)), axis=1) / 1.65)
            duration = max(0.22, float(sum(durations)))
            times = np.r_[0.0, np.cumsum(durations)]
            times *= duration / times[-1]
        else:
            times = np.linspace(0, duration, len(values))
        self.phases.append(
            Phase(
                title,
                list(names),
                values,
                times,
                self.joints.copy(),
                self.parcels.copy(),
                self.labels.copy(),
            )
        )
        self.ends.append((self.ends[-1] if self.ends else 0.0) + duration)
        self.joints.update(zip(names, values[-1]))

    def drive_joint(self, title, name, target, duration):
        self.phase(title, [name], [[self.joints[name]], [target]], duration)

    def transfer(self, planner, arm, part, target, destination, slot_angle=0.0):
        _, source, source_yaw = self.world[part.name]
        others = [obj for name, obj in self.world.items() if name != part.name]
        target_yaw = None
        if arm == "panda" and self.buffer_layout in ("compact10", *INDEPENDENT_PAD_LAYOUTS):
            target_yaw = (
                round(source_yaw / math.pi) * math.pi
                if destination.startswith("buffer")
                else math.radians(135)
            )
        scan_bottom = arm == "nero" and destination.startswith("inspection_slot")
        paths = planner.transfer(arm, self.joints, part, source, target, source_yaw, others, target_yaw,
                                 scan_bottom=scan_bottom)
        approach, descend, carry, lift, park, tool_yaw, out_yaw = paths
        names = arm_joints(arm)
        title = f"{arm.upper()}  /  {part.name}"
        self.phase(title + "  /  approach", names, approach)
        self.phase(title + "  /  pick", names, descend)
        self.drive_joint(
            title + "  /  close", FINGERS[arm], planner.grasp_travel(arm, part.jaw_width), 0.32
        )
        self.parcels[part.name] = Location(
            arm + "_grasp_tcp", (0.0, 0.0, part.grasp_height), tool_yaw - source_yaw, math.pi
        )
        if scan_bottom:
            goal = np.asarray(BOTTOM_SCAN) + [0, 0, part.grasp_height]
            distances = [np.linalg.norm(planner.arms[arm].tcp_position(q) - goal) for q in carry]
            stop = int(np.argmin(distances))
            if distances[stop] > 0.0003:
                raise RuntimeError("Loaded NERO path missed the bottom inspection pose")
            self.phase(title + "  /  lift to mirror", names, carry[:stop + 1])
            self.phase(title + "  /  bottom RGB inspection pose", duration=0.65)
            carry = carry[stop:]
        self.phase(title + "  /  carry", names, carry)
        if destination.startswith("inspection_slot"):
            loc = Location(destination, (0.0, 0.0, PLATE_THICKNESS), out_yaw - slot_angle)
        else:
            loc = Location("tabletop", tuple(target), out_yaw)
        self.parcels[part.name] = loc
        self.world[part.name] = (part, np.array(target), out_yaw)
        self.drive_joint(title + "  /  release at " + destination, FINGERS[arm], OPEN[arm], 0.32)
        self.phase(title + "  /  lift", names, lift)
        self.phase(title + "  /  park", names, park)

    def index(self, title):
        self.turns += 1
        self.drive_joint(title, "turntable_index_joint", self.turns * INDEX_ANGLE, 1.45)

    def prepare(self, planner):
        inlet, handoff = station(1), station(3)
        policy = FourParcelPolicy(self.buffer_layout)
        self.phase("Supply  /  four parcels", duration=1.2)
        if self.buffer_layout == "flow18":
            self.prepare_carousel(planner, policy)
        else:
            self.prepare_serial(planner, policy, inlet, handoff)
        if policy.deferred:
            self.phase("Supply complete  /  retrieve fragile parcels", duration=0.8)
        for fragile, target, destination in policy.finish():
            self.transfer(planner, "panda", fragile, target, destination)
        self.phase("Complete  /  4 on pallet  /  buffer empty", duration=3.5)

    def prepare_serial(self, planner, policy, inlet, handoff):
        for part in self.order:
            slot = (1, 3, 2)[self.turns % 3]
            spin = f"inspection_slot_{slot}_spin_joint"
            slot_angle = self.turns * INDEX_ANGLE + self.joints[spin]
            planner.node.get_logger().info(f"Planning {part.name} via slot {slot}")
            self.transfer(planner, "nero", part, inlet, f"inspection_slot_{slot}", slot_angle)
            self.index(f"Index  /  {part.name} to inspection")
            self.drive_joint(f"Inspect  /  {part.name}", spin, self.joints[spin] + math.tau, 1.7)
            self.labels[part.name] = part.label
            self.phase(f"Mock label  /  {part.name} = {part.label}", duration=0.65)
            # Finish the inspection spin with a repeatable grasp orientation at Panda's station.
            handoff_yaw = math.radians(135)
            predicted_yaw = self.world[part.name][2] + 2 * INDEX_ANGLE
            correction = math.remainder(handoff_yaw - predicted_yaw, math.tau)
            self.drive_joint(
                f"Orient  /  {part.name} for Panda", spin, self.joints[spin] + correction, 0.7
            )
            self.index(f"Index  /  {part.name} to handoff")
            self.world[part.name] = (part, handoff, handoff_yaw)
            target, destination = policy.accept(part)
            self.transfer(planner, "panda", part, target, destination)
    def prepare_carousel(self, planner, policy):
        handoff_yaw = math.radians(135)
        for turn, (incoming, inspecting, outgoing) in enumerate(carousel_stops(self.order)):
            if outgoing:
                target, destination = policy.accept(outgoing)
                self.transfer(planner, "panda", outgoing, target, destination)
            if inspecting:
                slot = (1 - turn) % 3 + 1
                spin = f"inspection_slot_{slot}_spin_joint"
                self.drive_joint(f"Inspect  /  {inspecting.name}", spin,
                                 self.joints[spin] + math.tau, 1.7)
                self.labels[inspecting.name] = inspecting.label
                self.phase(f"Mock label  /  {inspecting.name} = {inspecting.label}", duration=0.65)
                _, point, yaw = self.world[inspecting.name]
                correction = math.remainder(handoff_yaw - yaw - INDEX_ANGLE, math.tau)
                self.drive_joint(f"Orient  /  {inspecting.name} for Panda", spin,
                                 self.joints[spin] + correction, 0.7)
                self.world[inspecting.name] = (inspecting, point, yaw + correction)
            if incoming:
                slot = (-turn) % 3 + 1
                spin = f"inspection_slot_{slot}_spin_joint"
                angle = self.joints["turntable_index_joint"] + self.joints[spin]
                self.transfer(planner, "nero", incoming, station(1), f"inspection_slot_{slot}", angle)
            onboard = [(part, station_number) for part, station_number in
                       ((incoming, 1), (inspecting, 2)) if part is not None]
            if onboard:
                self.check_index_clearance(planner, onboard)
                self.index(f"Index  /  advance {len(onboard)} parcels")
                for part, number in onboard:
                    _, _, yaw = self.world[part.name]
                    self.world[part.name] = (part, station(number, INDEX_ANGLE), yaw + INDEX_ANGLE)

    def check_index_clearance(self, planner, onboard):
        rotating_ids = {part.name for part, _ in onboard}
        stationary = [obj for ident, obj in self.world.items() if ident not in rotating_ids]
        # Use the parked joint poses and sampled parcel positions throughout the same index.
        for delta in np.linspace(0, INDEX_ANGLE, 13):
            moving = [(part, station(number, delta), self.world[part.name][2] + delta)
                      for part, number in onboard]
            planner.obstacles([*stationary, *moving])
            joints = self.joints.copy()
            joints["turntable_index_joint"] += delta
            for arm in ("panda", "nero"):
                pose = [[joints[name] for name in arm_joints(arm)]]
                if not planner.collision_free(arm, joints, pose):
                    raise RuntimeError(f"{arm} obstructs the occupied carousel during index")


class PlacementPlayback(Mission):
    """Replay the checked endpoint of each transfer with both arms in their observation poses."""

    def __init__(self, mission, seed, labels, pallets, buffer_layout="standard8"):
        status, items, moves, places, peak = plan(mission, seed, labels, pallets, buffer_layout)
        self.display_parts = [(p.id, p.kind, size(p.kind, 0)[2] * 0.001) for p in items]
        self.joints = initial_joints()
        self.parcels, self.labels = {}, {}
        self.phases, self.ends = [], []
        self.turns = 0
        self.buffered = set()
        if buffer_layout == "flow18":
            self.prepare_geometry_carousel(items, iter(moves))
        else:
            self.prepare_geometry_serial(items, moves)
        self.finish_geometry(status, items, places, peak)

    def prepare_geometry_serial(self, items, moves):
        self.phase("Placement geometry  /  inspection handoff", duration=0.8)
        incoming = iter(items)
        next_item = next(incoming, None)
        for move in moves:
            if not isinstance(move, PalletExchange):
                if next_item is not None and next_item.id not in self.parcels:
                    self.parcels[next_item.id] = Location(
                        "tabletop", (HANDOFF.x * 0.001, HANDOFF.y * 0.001, HANDOFF.z * 0.001), 0.0
                    )
                    self.labels[next_item.id] = next_item.label
                    self.phase(f"Inspected  /  {next_item.id} [{next_item.label}]", duration=0.50)
                if move.source == HANDOFF:
                    if next_item is None or next_item.id != move.item:
                        raise ValueError("handoff order mismatch")
                    next_item = next(incoming, None)
            self.place_endpoint(move)

    def place_endpoint(self, move):
        if isinstance(move, PalletExchange):
            self.phase("Exchange required  /  loaded pallet", duration=1.5)
            for ident in move.outgoing:
                del self.parcels[ident]
            self.phase("Simulated exchange  /  empty pallet in place", duration=1.5)
            return
        target = move.target
        self.parcels[move.item] = Location(
            "tabletop", (target.x * 0.001, target.y * 0.001, target.z * 0.001),
            target.turn * math.pi / 2,
        )
        self.buffered.discard(move.item)
        if target.surface == "buffer":
            self.buffered.add(move.item)
        where = f"buffer {target.slot}" if target.surface == "buffer" else "pallet"
        self.phase(f"Placement  /  {move.item} to {where}  /  buffer {len(self.buffered)}", duration=0.70)

    def prepare_geometry_carousel(self, items, moves):
        self.phase("Placement geometry  /  three carousel stations", duration=0.8)
        for turn, (incoming, inspecting, outgoing) in enumerate(carousel_stops(items)):
            if outgoing:
                for move in moves:
                    self.place_endpoint(move)
                    if not isinstance(move, PalletExchange) and move.source == HANDOFF:
                        if move.item != outgoing.id:
                            raise ValueError("carousel handoff order mismatch")
                        break
                else:
                    raise ValueError("missing carousel handoff")
            if inspecting:
                slot = (1 - turn) % 3 + 1
                spin = f"inspection_slot_{slot}_spin_joint"
                self.drive_joint(f"Inspect  /  {inspecting.id}", spin, self.joints[spin] + math.tau, 1.7)
                self.labels[inspecting.id] = inspecting.label
                self.phase(f"Mock label  /  {inspecting.id} = {inspecting.label}", duration=0.65)
            if incoming:
                self.phase(f"Bottom observation  /  {incoming.id}", duration=0.65)
                slot = (-turn) % 3 + 1
                self.parcels[incoming.id] = Location(f"inspection_slot_{slot}", (0, 0, PLATE_THICKNESS), 0)
                self.labels[incoming.id] = "?"
                self.phase(f"Inlet  /  {incoming.id}", duration=0.50)
            if incoming or inspecting:
                self.index(f"Index  /  {turn + 1}")
        for move in moves:
            self.place_endpoint(move)
        self.phase(f"Carousel  /  {self.turns} indices", duration=0.6)

    def finish_geometry(self, status, items, places, peak):
        landed = sum(p.surface in ("pallet", "dispatched") for p in places.values())
        self.phase(
            f"{status}  /  pallet {landed} of {len(items)}  /  buffer {len(self.buffered)}  /  peak {peak}",
            duration=4,
        )


class Player(Node):
    def __init__(self, mission, seed):
        super().__init__("cell_demo", namespace="/palletizing_preview")
        self.mission, self.seed = mission, seed
        self.jpub = self.create_publisher(JointState, "joint_states", 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.mpub = self.create_publisher(MarkerArray, "demo_markers", qos)
        self.status = self.create_publisher(String, "demo_status", qos)
        self.last_phase = None

    def publish(self, title, joints, locations, labels, phase_index, cycle):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name, msg.position = list(joints), list(map(float, joints.values()))
        self.jpub.publish(msg)
        markers = []
        for i, (ident, kind, height) in enumerate(self.mission.display_parts):
            if ident not in locations:
                for ns in ("parcels", "labels"):
                    marker = Marker(ns=ns, id=i, action=Marker.DELETE)
                    marker.header.frame_id = "tabletop"
                    markers.append(marker)
                continue
            loc = locations[ident]
            mesh = Marker(ns="parcels", id=i, type=Marker.MESH_RESOURCE, frame_locked=True)
            mesh.header.frame_id = loc.frame
            mesh.pose = pose_msg(loc.point, loc.yaw, loc.roll)
            mesh.mesh_resource = (STL / "objects" / (kind + ".stl")).as_uri()
            mesh.scale.x = mesh.scale.y = mesh.scale.z = 0.001
            mesh.color.r, mesh.color.g, mesh.color.b = COLORS[labels[ident]]
            mesh.color.a = 1.0
            label = Marker(ns="labels", id=i, type=Marker.TEXT_VIEW_FACING, frame_locked=True)
            label.header.frame_id = loc.frame
            sign = -1 if loc.roll else 1
            label.pose = pose_msg(np.array(loc.point) + [0.0, 0.0, sign * (height + 0.019)])
            label.text = f"{ident}[{labels[ident]}]"
            label.scale.z = 0.015 if len(self.mission.display_parts) > 4 else 0.030
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            markers.extend((mesh, label))
        banner = Marker(ns="phase", id=0, type=Marker.TEXT_VIEW_FACING)
        banner.header.frame_id = "tabletop"
        banner.pose = pose_msg((0.0, -0.515, 0.120))
        # RViz's 3D text gives spaces a large width at this drawing scale.
        banner.text = title.replace("  /  ", "/").replace(" ", "-")
        banner.scale.z = 0.040
        banner.color.r = banner.color.g = banner.color.b = banner.color.a = 1.0
        markers.append(banner)
        self.mpub.publish(MarkerArray(markers=markers))
        if (cycle, phase_index) != self.last_phase:
            self.last_phase = (cycle, phase_index)
            status = {
                "seed": self.seed,
                "cycle": cycle,
                "phase": title,
                "index": phase_index,
                "frames": {name: loc.frame for name, loc in locations.items()},
                "labels": labels,
                "poses": {name: list(loc.point) for name, loc in locations.items()},
            }
            self.status.publish(String(data=json.dumps(status)))
            self.get_logger().info(title)

    def play(self, speed, loop):
        mission = self.mission
        start = time.monotonic()

        def tick():
            elapsed = (time.monotonic() - start) * speed
            total = mission.ends[-1]
            cycle = int(elapsed / total) if loop else 0
            t = elapsed % total if loop else min(elapsed, total)
            i = min(bisect.bisect_right(mission.ends, t), len(mission.phases) - 1)
            ph = mission.phases[i]
            offset = t - (mission.ends[i - 1] if i else 0.0)
            joints = ph.start_joints.copy()
            for col, name in enumerate(ph.names):
                joints[name] = np.interp(offset, ph.times, ph.values[:, col])
            self.publish(ph.title, joints, ph.parcels, ph.labels, i, cycle)

        self.create_timer(1 / 30, tick)
        rclpy.spin(self)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--speed", type=float, default=1.0)
    parser.add_argument("--loop", choices=("true", "false"), default="true")
    parser.add_argument("--mission", choices=("four", "base", "challenge"), default="four")
    parser.add_argument(
        "--labels", choices=("auto", "practice", "random", "heavy", "fragile"), default="auto"
    )
    parser.add_argument("--pallets", type=int, choices=(1, 2), default=1)
    parser.add_argument("--panda-tip-mm", type=float)
    parser.add_argument("--buffer-layout", choices=BUFFER_LAYOUTS, default="standard8")
    args = parser.parse_args()
    if not math.isfinite(args.speed) or args.speed <= 0 or args.seed < 0:
        parser.error("Use a nonnegative seed and positive finite playback speed.")
    rclpy.init(args=[])
    labels = (
        args.labels if args.labels != "auto" else ("practice" if args.mission == "four" else "random")
    )
    mission = (
        Mission(args.seed, labels, args.buffer_layout)
        if args.mission == "four"
        else PlacementPlayback(args.mission, args.seed, labels, args.pallets, args.buffer_layout)
    )
    node = Player(mission, args.seed)
    initial = (mission.joints.copy(), mission.parcels.copy(), mission.labels.copy())

    def publish_wait():
        node.publish("Planning  /  MoveIt 2", *initial, -1, 0)

    try:
        if args.mission == "four":
            timer = node.create_timer(0.20, publish_wait)
            planner = Planner(
                node, np.random.default_rng(args.seed + 1), args.panda_tip_mm, args.buffer_layout
            )
            mission.prepare(planner)
            node.destroy_timer(timer)
        node.get_logger().info(
            f"Plan ready: {len(mission.phases)} phases, {mission.turns} indices, {mission.ends[-1]:.1f} playback seconds"
        )
        node.play(args.speed, args.loop == "true")
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
