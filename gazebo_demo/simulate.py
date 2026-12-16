"""Supply and pack labelled parcels in Gazebo Classic through ROS 2."""

import argparse
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import time

from gazebo_msgs.srv import DeleteEntity, GetEntityState, SetEntityState, SpawnEntity
from geometry_msgs.msg import Pose, Twist
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock

from packing import (
    BIN_DEPTH, BIN_HEIGHT, BIN_WIDTH, BUFFER_SIZE, OnlinePacking, iter_batches,
    mission_size, polygon_area, polygon_intersection, profile,
)


MM = 0.001
SURFACE_Z = 0.035
TRAY_X = 0.40
STAGING_X = -0.30
BUFFER_X, BUFFER_Y = -0.30, -0.42
CLEARANCE_Z = 0.27
RELEASE_GAP = 0.001
LABEL_COLOR = {"N": "0.15 0.55 0.67 1", "H": "0.81 0.24 0.18 1", "F": "0.90 0.59 0.13 1"}


@dataclass(frozen=True)
class Layout:
    surface: float = SURFACE_Z
    tray: tuple[float, float] = (TRAY_X, 0.)
    staging: tuple[float, float] = (STAGING_X, 0.)
    buffer: tuple[float, float] = (BUFFER_X, BUFFER_Y)


PROXY_LAYOUT = Layout()


@dataclass(frozen=True)
class Site:
    x: float
    y: float
    z: float
    yaw: float = 0.0


def to_pose(site):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = site.x, site.y, site.z
    pose.orientation.z = math.sin(site.yaw / 2)
    pose.orientation.w = math.cos(site.yaw / 2)
    return pose


def yaw_of(pose):
    q = pose.orientation
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


def to_site(pose):
    p = pose.position
    return Site(p.x, p.y, p.z, yaw_of(pose))


def interpolate(start, end, fraction):
    yaw_delta = math.remainder(end.yaw - start.yaw, 2 * math.pi)
    return Site(
        start.x + fraction * (end.x - start.x),
        start.y + fraction * (end.y - start.y),
        start.z + fraction * (end.z - start.z),
        start.yaw + fraction * yaw_delta,
    )


def staging_site(item, index, layout=PROXY_LAYOUT, *, batch_count=None):
    if batch_count == 1:
        dx, dy = 0., 0.
    elif batch_count == 3:
        dx, dy = ((-0.125, -0.08), (0.125, -0.08), (0., 0.08))[index]
    else:
        dx = -0.125 if index % 2 == 0 else 0.125
        dy = (index // 2 - 1) * (0.35 / 3)
    return Site(
        layout.staging[0] + dx,
        layout.staging[1] + dy,
        layout.surface + item.dimensions[2] * MM / 2,
    )


def target_site(placement, buffered=False, layout=PROXY_LAYOUT):
    cx, cy = layout.buffer if buffered else layout.tray
    width, depth = (BUFFER_SIZE, BUFFER_SIZE) if buffered else (BIN_WIDTH, BIN_DEPTH)
    return Site(
        cx + (placement.x + placement.width / 2 - width / 2) * MM,
        cy + (placement.y + placement.depth / 2 - depth / 2) * MM,
        layout.surface + (placement.z + placement.height / 2) * MM,
        placement.yaw,
    )


def box(width, depth, height):
    return f"<box><size>{width} {depth} {height}</size></box>"


def parts(item):
    width, depth, height = (side * MM for side in item.dimensions)
    if item.shape == "box":
        return [(box(width, depth, height), 0.0)]
    if item.shape == "cylinder":
        return [(f"<cylinder><radius>{width / 2}</radius><length>{height}</length></cylinder>", 0.0)]
    # Three centred rectangles span the six vertices of the regular hexagon.
    rectangle = box(depth / math.sqrt(3), depth, height)
    return [(rectangle, angle) for angle in (0.0, math.pi / 3, -math.pi / 3)]


def model_xml(item, name, held):
    width, depth, height = (side * MM for side in item.dimensions)
    mass = item.mass_g / 1000
    color = LABEL_COLOR[item.label]
    inertias = (mass / 12 * (depth**2 + height**2), mass / 12 * (width**2 + height**2),
                mass / 12 * (width**2 + depth**2))
    inertial = (f"<inertial><mass>{mass}</mass><inertia>"
                f"<ixx>{inertias[0]}</ixx><iyy>{inertias[1]}</iyy><izz>{inertias[2]}</izz>"
                "</inertia></inertial>")
    elements = []
    for index, (geometry, angle) in enumerate(parts(item)):
        pose_geometry = f"<pose>0 0 0 0 0 {angle}</pose><geometry>{geometry}</geometry>"
        elements.append(f'<visual name="shape_{index}">{pose_geometry}'
                        f"<material><ambient>{color}</ambient><diffuse>{color}</diffuse></material></visual>")
        if not held:
            elements.append(
                f'<collision name="shape_{index}">{pose_geometry}'
                "<surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction>"
                "<contact><ode><min_depth>0.0001</min_depth><max_vel>0.04</max_vel></ode></contact>"
                "</surface></collision>"
            )
    # A white sticker and a dark letter are visual only.
    elements.append(f'<visual name="sticker"><pose>0 0 {height / 2 + 0.0002} 0 0 0</pose>'
                    f"<geometry>{box(0.035, 0.035, 0.0003)}</geometry>"
                    "<material><ambient>0.95 0.95 0.9 1</ambient><diffuse>0.95 0.95 0.9 1</diffuse>"
                    "</material></visual>")
    strokes = {
        "N": ((-0.007, 0, math.pi / 2, 0.017), (0.007, 0, math.pi / 2, 0.017), (0, 0, -0.86, 0.022)),
        "H": ((-0.007, 0, math.pi / 2, 0.017), (0.007, 0, math.pi / 2, 0.017), (0, 0, 0, 0.014)),
        "F": ((-0.006, 0, math.pi / 2, 0.017), (0, 0.007, 0, 0.014), (-0.002, 0, 0, 0.009)),
    }
    for index, (x, y, angle, length) in enumerate(strokes[item.label]):
        elements.append(f'<visual name="ink_{index}"><pose>{x} {y} {height / 2 + 0.0007} 0 0 {angle}</pose>'
                        f"<geometry>{box(length, 0.003, 0.0002)}</geometry>"
                        "<material><ambient>0.05 0.05 0.05 1</ambient></material></visual>")
    static = "true" if held else "false"
    return (f'<sdf version="1.6"><model name="{name}"><static>{static}</static>'
            f'<link name="body">{inertial}{"".join(elements)}</link></model></sdf>')


class Gazebo(Node):
    def __init__(self, pace, layout=PROXY_LAYOUT):
        super().__init__("palletizing_demo")
        self.pace = pace
        self.layout = layout
        self.sim_time = 0.0
        self.clock = self.create_subscription(Clock, "/clock", self.on_clock, qos_profile_sensor_data)
        self.spawn_srv = self.create_client(SpawnEntity, "/spawn_entity")
        self.delete_srv = self.create_client(DeleteEntity, "/delete_entity")
        self.get_srv = self.create_client(GetEntityState, "/gazebo/get_entity_state")
        self.set_srv = self.create_client(SetEntityState, "/gazebo/set_entity_state")
        self.tray_velocity = self.create_publisher(Twist, "/tray/cmd_vel", 10)
        for client in (self.spawn_srv, self.delete_srv, self.get_srv, self.set_srv):
            if not client.wait_for_service(timeout_sec=20):
                raise RuntimeError(f"Gazebo service unavailable: {client.srv_name}")

    def on_clock(self, msg):
        self.sim_time = msg.clock.sec + msg.clock.nanosec / 1e9

    def wait_sim(self, duration):
        end = self.sim_time + duration
        timeout = time.monotonic() + max(8.0, duration * 4)
        while self.sim_time < end:
            if time.monotonic() > timeout:
                raise RuntimeError("Gazebo simulation clock stopped")
            rclpy.spin_once(self, timeout_sec=0.15)

    def request(self, client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=8)
        if not future.done():
            future.cancel()
            raise RuntimeError(f"Gazebo service timed out: {client.srv_name}")
        response = future.result()
        if not response.success:
            raise RuntimeError(f"{client.srv_name}: {getattr(response, 'status_message', request)}")
        return response

    def spawn(self, item, site, *, held=False):
        name = "held_" + item.id if held else item.id
        message = SpawnEntity.Request()
        message.name = name
        message.xml = model_xml(item, name, held)
        message.initial_pose = to_pose(site)
        message.reference_frame = "world"
        self.request(self.spawn_srv, message)
        return name

    def delete(self, name):
        request = DeleteEntity.Request()
        request.name = name
        self.request(self.delete_srv, request)

    def state(self, name):
        request = GetEntityState.Request()
        request.name = name
        request.reference_frame = "world"
        return self.request(self.get_srv, request).state

    def move(self, name, site):
        request = SetEntityState.Request()
        request.state.name = name
        request.state.pose = to_pose(site)
        request.state.reference_frame = "world"
        self.request(self.set_srv, request)

    def set_tool(self, site, height):
        self.move("virtual_tool", Site(site.x, site.y, site.z + height / 2, site.yaw))

    def transfer(self, item, destination):
        source = to_site(self.state(item.id).pose)
        height = item.dimensions[2] * MM
        release = Site(destination.x, destination.y, destination.z + RELEASE_GAP, destination.yaw)
        waypoints = (source, Site(source.x, source.y, CLEARANCE_Z, source.yaw),
                     Site(release.x, release.y, CLEARANCE_Z, release.yaw), release)
        self.set_tool(source, height)
        self.delete(item.id)
        held_name = self.spawn(item, source, held=True)
        steps = 6 if self.pace else 1
        for start, end in zip(waypoints, waypoints[1:]):
            for step in range(1, steps + 1):
                site = interpolate(start, end, step / steps)
                self.move(held_name, site)
                self.set_tool(site, height)
                if self.pace:
                    time.sleep(self.pace / (steps * 3))
        self.delete(held_name)
        self.spawn(item, release)
        self.set_tool(waypoints[2], height)
        self.wait_sim(0.15)

    def slide_tray(self):
        self.wait_sim(0.15)
        if not self.tray_velocity.get_subscription_count():
            raise RuntimeError("Tray slide controller is unavailable (/tray/cmd_vel)")
        start_x = self.state("tray").pose.position.x
        goal_x = start_x + 0.100
        try:
            for _ in range(140):
                x = self.state("tray").pose.position.x
                remaining = goal_x - x
                if abs(remaining) <= 0.0008:
                    break
                command = Twist()
                command.linear.x = max(-0.12, min(0.12, 6 * remaining))
                self.tray_velocity.publish(command)
                self.wait_sim(0.04)
        finally:
            stop = Twist()
            for _ in range(3):
                self.tray_velocity.publish(stop)
                self.wait_sim(0.04)
        self.wait_sim(0.65)
        return self.state("tray").pose.position.x - start_x


def status_of(placement, pose, tray_offset, layout=PROXY_LAYOUT):
    position = to_site(pose)
    target = target_site(placement, layout=layout)
    error = (position.x - target.x - tray_offset, position.y - target.y, position.z - target.z)
    tilt = math.acos(max(-1.0, min(1.0, 1 - 2 * (pose.orientation.x**2 + pose.orientation.y**2))))
    yaw_error = math.remainder(position.yaw - target.yaw, math.pi)
    if placement.item.shape == "cylinder":
        yaw_error = 0.0
    if placement.item.shape == "hexagon":
        yaw_error = math.remainder(position.yaw - target.yaw, math.pi / 3)
    width, depth, height = (side * MM for side in placement.item.dimensions)
    if placement.item.shape == "cylinder":
        half_x, half_y = width / 2, depth / 2
    elif placement.item.shape == "hexagon":
        radius = depth / math.sqrt(3)
        half_x = max(abs(radius * math.cos(position.yaw + i * math.pi / 3)) for i in range(6))
        half_y = max(abs(radius * math.sin(position.yaw + i * math.pi / 3)) for i in range(6))
    else:
        cosine, sine = abs(math.cos(position.yaw)), abs(math.sin(position.yaw))
        half_x, half_y = (width * cosine + depth * sine) / 2, (width * sine + depth * cosine) / 2
    inside = (abs(position.x - layout.tray[0] - tray_offset) + half_x <= BIN_WIDTH * MM / 2 + 0.002
              and abs(position.y - layout.tray[1]) + half_y <= BIN_DEPTH * MM / 2 + 0.002
              and position.z + height / 2 <= layout.surface + BIN_HEIGHT * MM + 0.002)
    settled = inside and abs(error[2]) <= 0.005 and tilt <= math.radians(5)
    bottom = position.z - height / 2
    return {
        "site": asdict(position),
        "error_mm": [round(value / MM, 3) for value in error],
        "tilt_deg": round(math.degrees(tilt), 3),
        "yaw_error_deg": round(math.degrees(yaw_error), 3),
        "inside": inside,
        "bottom_mm": round(bottom / MM, 3),
        "settled": settled,
    }


def volume(item):
    width, depth, height = item.dimensions
    if item.shape == "cylinder":
        return math.pi * (width / 2)**2 * height
    if item.shape == "hexagon":
        return math.sqrt(3) / 2 * depth**2 * height
    return width * depth * height


def rules_from_measurements(placements, measured, layout=PROXY_LAYOUT):
    footprints = {}
    for placement in placements:
        item = placement.item
        site = measured[item.id]["site"]
        x, y, yaw = site["x"], site["y"], site["yaw"]
        cosine, sine = math.cos(yaw), math.sin(yaw)
        footprints[item.id] = tuple(
            (x / MM + px * cosine - py * sine, y / MM + px * sine + py * cosine)
            for px, py in profile(item.kind, 0.0)
        )
    broken = {}
    for placement in placements:
        item = placement.item
        bottom = measured[item.id]["bottom_mm"]
        if item.label == "H" and abs(bottom - layout.surface / MM) > 2.0:
            broken[item.id] = "heavy_not_on_floor"
        if item.label == "F":
            top = bottom + placement.height
            covers = [
                other.item.id for other in placements
                if other.item != item
                and measured[other.item.id]["bottom_mm"] >= top - 2
                and polygon_area(polygon_intersection(
                    footprints[other.item.id], footprints[item.id],
                )) > 4.0
            ]
            if covers:
                broken[item.id] = f"load_over_fragile: {', '.join(covers)}"
    return broken


def run(client, batches, args, *, max_transfers=None):
    item_total = mission_size(args.mission)
    batch_size = args.batch_size
    planner = OnlinePacking(item_total, reserve_floor=args.mission == "challenge", batch_size=batch_size)
    preflight = getattr(client, "can_transfer", None)
    feasible = None
    if preflight is not None:
        def feasible(action, entry):
            return preflight(entry.item, target_site(entry, action == "buffer", client.layout))

    timings = []
    placed = []
    sent_to_buffer = []
    arrivals = []
    received_batches = []
    decisions = []
    rejected = set()
    transfer_count = 0
    error = None
    hit_limit = False
    client.wait_sim(0.2)
    for number, batch in enumerate(batches, 1):
        start = client.sim_time
        for index, item in enumerate(batch):
            if index and args.arrival_delay:
                client.wait_sim(args.arrival_delay)
            stage = staging_site(item, index, client.layout, batch_count=len(batch))
            client.spawn(item, Site(stage.x, stage.y, stage.z + RELEASE_GAP))
            arrivals.append({"batch": number, "item": item.id, "sim_s": round(client.sim_time, 3)})
            print(f"  arrived #{len(arrivals):02d} {item.kind}/{item.label} (batch {number})")
        received_batches.append(batch)
        client.wait_sim(0.2)
        try:
            check = getattr(client, "check_occupancy", None)
            observed = check(placed) if check is not None else placed
            planner.observe_tray(observed)
            batch_events = planner.accept_batch(batch, feasible=feasible)
        except RuntimeError as exc:
            error = f"batch {number} planning: {exc}"
            print(f"   failed: {error}", flush=True)
            break
        approved = " → ".join(f"{entry.item.kind}/{action}" for action, entry in batch_events)
        print(f"Batch {number} decision: {approved or 'no admissible transfer'}")
        decision = {
            "batch": number,
            "arrived": [item.id for item in batch],
            "decided_at_sim_s": round(client.sim_time, 3),
            "occupied_before": [entry.item.id for entry in placed],
            "tray_position_updates": [
                {"item": current.item.id, "xy_mm": [current.x, current.y], "goal_xy_mm": [goal.x, goal.y]}
                for goal, current in zip(placed, observed) if (goal.x, goal.y) != (current.x, current.y)
            ],
            "moves": [{"action": action, **asdict(entry)} for action, entry in batch_events],
        }
        decisions.append(decision)
        handled = set()
        for action, entry in batch_events:
            buffered = action == "buffer"
            destination = target_site(entry, buffered, client.layout)
            try:
                client.transfer(entry.item, destination)
            except RuntimeError as exc:
                error = f"{entry.item.id}: {exc}"
                print(f"   failed: {error}", flush=True)
                break
            handled.add(entry.item.id)
            (sent_to_buffer if buffered else placed).append(entry)
            transfer_count += 1
            print(f"   {action:6} {entry.item.id} at ({entry.x}, {entry.y}, {entry.z}) mm")
            if max_transfers is not None and transfer_count >= max_transfers:
                hit_limit = True
                break
        timings.append(round(client.sim_time - start, 3))
        if error is not None or hit_limit:
            break
        for item in batch:
            if item.id not in handled:
                print(f"   removed from staging after no admissible placement or buffer slot: {item.id}")
                client.delete(item.id)
                rejected.add(item.id)
        decision["finished_at_sim_s"] = round(client.sim_time, 3)
    supplied = len(arrivals)
    complete_supply = not hit_limit and error is None and supplied == item_total
    plan = planner.finish() if complete_supply else planner.plan
    client.wait_sim(0.65)
    before = {p.item.id: status_of(p, client.state(p.item.id).pose, 0.0, client.layout) for p in placed}
    if error is None:
        if hasattr(client, "before_slide"):
            try:
                client.before_slide()
            except RuntimeError as exc:
                error = f"parking: {exc}"
        tray_offset = client.slide_tray() if error is None else 0.
    else:
        tray_offset = 0.
    after = {p.item.id: status_of(p, client.state(p.item.id).pose, tray_offset, client.layout) for p in placed}
    rules_before = rules_from_measurements(placed, before, client.layout)
    rules_after = rules_from_measurements(placed, after, client.layout)
    slide_passed = abs(tray_offset - 0.100) <= 0.002
    stable = []
    for placement in placed:
        name = placement.item.id
        first = before[name]["site"]
        last = after[name]["site"]
        travel_mm = math.hypot(last["x"] - first["x"] - tray_offset, last["y"] - first["y"]) / MM
        after[name]["tray_relative_motion_mm"] = round(travel_mm, 3)
        if (slide_passed and before[name]["settled"] and after[name]["settled"] and travel_mm <= 10.0
                and name not in rules_before and name not in rules_after):
            stable.append(placement)
    success = (error is None and slide_passed
               and (complete_supply and len(stable) == supplied
                    or hit_limit and placed and len(stable) == len(placed)))
    handled_ids = rejected.union(p.item.id for p in (*placed, *sent_to_buffer))
    return {
        "mission": args.mission,
        "seed": args.seed,
        "shuffle_labels": args.shuffle_labels,
        "batch_size": batch_size,
        "batches": [[asdict(item) for item in batch] for batch in received_batches],
        "arrival_events": arrivals,
        "batch_decisions": decisions,
        "placements": [asdict(p) for p in placed],
        "buffer_transfers": [asdict(p) for p in sent_to_buffer],
        "unplaced": [asdict(item) for item in plan.unplaced],
        "unprocessed_arrived": [event["item"] for event in arrivals if event["item"] not in handled_ids],
        "mission_items": item_total,
        "supplied": supplied,
        "unarrived": item_total - supplied,
        "planned": len(plan.placements),
        "executed_transfers": transfer_count,
        "transfer_limit": max_transfers,
        "execution_error": error,
        "settled_before_slide": sum(item["settled"] for item in before.values()),
        "stable_after_slide": len(stable),
        "tray_travel_mm": round(tray_offset / MM, 3),
        "packed_volume_pct": round(100 * sum(volume(p.item) for p in stable) / (BIN_WIDTH * BIN_DEPTH * BIN_HEIGHT), 2),
        "batch_replay_sim_seconds": timings,
        "before_slide": before,
        "after_slide": after,
        "measured_rule_violations_before_slide": rules_before,
        "measured_rule_violations_after_slide": rules_after,
        "success": bool(success),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mission", choices=("base", "challenge"), default="base")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--batch-size", type=int, choices=(1, 3),
                        help="fixed arrivals per batch; omitted uses 4 to 6")
    labels = parser.add_mutually_exclusive_group()
    labels.add_argument("--fixed-labels", dest="shuffle_labels", action="store_false",
                        help="keep the practice set's preassigned labels (default)")
    labels.add_argument("--shuffle-labels", dest="shuffle_labels", action="store_true",
                        help="also reassign labels before the first arrival")
    parser.set_defaults(shuffle_labels=False)
    parser.add_argument("--pace", type=float, default=0.0, help="animation seconds per transfer")
    parser.add_argument("--arrival-delay", type=float, default=0.35, help="simulation seconds between arrivals")
    parser.add_argument("--result", type=Path, help="report path relative to gazebo_demo")
    args = parser.parse_args()
    if not math.isfinite(args.pace) or args.pace < 0:
        parser.error("--pace must be finite and nonnegative")
    if not math.isfinite(args.arrival_delay) or args.arrival_delay < 0:
        parser.error("--arrival-delay must be finite and nonnegative")
    label_mode = "" if args.shuffle_labels else "_fixed"
    supply_mode = f"_batch{args.batch_size}" if args.batch_size else ""
    path = args.result or Path(f"results/{args.mission}_{args.seed}{label_mode}{supply_mode}.json")
    arrivals = iter_batches(args.mission, args.seed, shuffle_labels=args.shuffle_labels,
                           batch_size=args.batch_size)
    rclpy.init()
    client = Gazebo(args.pace)
    try:
        result = run(client, arrivals, args)
    finally:
        client.destroy_node()
        rclpy.shutdown()
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(result, indent=2) + "\n")
    print(f'Gazebo: {result["stable_after_slide"]}/{result["supplied"]} stable; '
          f'tray moved {result["tray_travel_mm"]:.2f} mm; report {path}')
    return 0 if result["success"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
