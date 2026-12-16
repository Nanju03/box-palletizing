"""Panda pick and place in Gazebo with MoveIt 2 planning and execution."""

import argparse
from dataclasses import replace
import json
import math
from pathlib import Path
from secrets import randbits
import xml.etree.ElementTree as ET

import rclpy
from gazebo_msgs.srv import DeleteEntity
from geometry_msgs.msg import Pose

from packing import BIN_HEIGHT, iter_batches
from simulate import Gazebo, Layout, MM, Site, rules_from_measurements, run, status_of, to_pose, to_site


LAYOUT = Layout(surface=0.20, tray=(0.34, 0.305), staging=(0.325, -0.305), buffer=(0.49, 0.0))
READY = [0.0, -math.pi / 4, 0.0, -3 * math.pi / 4, 0.0, math.pi / 2, math.pi / 4]
TOOL_TIP = 0.145
GRASP_GAP = 0.002
RELEASE_GAPS = (0.003, 0.010, 0.018, 0.026, 0.034)
WRIST_ENTITY = "panda::panda_link7"
WRIST_TO_FLANGE = 0.107
WRIST_ANGLES = (0, -math.pi / 2, math.pi / 2, math.pi,
                math.pi / 4, -math.pi / 4, 3 * math.pi / 4, -3 * math.pi / 4)


class UnreachableTransfer(RuntimeError):
    """No collision-free pickup and release posture was found before grasping."""


def write_world(source, output, *, fast=False):
    tree = ET.parse(source)
    world = tree.find("world")
    world.remove(world.find("model[@name='virtual_tool']"))
    hand_plugin = ET.SubElement(world, "plugin", name="pallet_grasp", filename="libpallet_grasp.so")
    ET.SubElement(hand_plugin, "tool_link").text = "panda_link7"
    ET.SubElement(hand_plugin, "max_distance").text = "0.33"
    ET.SubElement(hand_plugin, "kinematic_hold").text = "true"
    if fast:
        world.find("physics/real_time_update_rate").text = "3000"
        world.find("physics/real_time_factor").text = "3"
    world.find("gui/camera/pose").text = "1.18 -1.42 1.36 0 0.65 2.10"
    world.find("model[@name='ground']/pose").text = "0 0 -0.005 0 0 0"
    world.find("model[@name='tray']/pose").text = (
        f"{LAYOUT.tray[0]} {LAYOUT.tray[1]} {LAYOUT.surface - 0.035} 0 0 0"
    )
    for name, center, width, depth, z_top in (
        ("staging", LAYOUT.staging, .500, .350, LAYOUT.surface),
        ("buffer", LAYOUT.buffer, .250, .250, LAYOUT.surface),
    ):
        model = world.find(f"model[@name='{name}']")
        model.find("pose").text = f"{center[0]} {center[1]} {z_top / 2} 0 0 0"
        for kind in ("collision", "visual"):
            model.find(f"link/{kind}/geometry/box/size").text = f"{width} {depth} {z_top}"
    bench = ET.fromstring("""
      <model name="tray_stand"><static>true</static><link name="stand">
        <collision name="stand"><geometry><box><size>0.550 0.324 0.175</size></box></geometry></collision>
        <visual name="stand"><geometry><box><size>0.550 0.324 0.175</size></box></geometry>
          <material><ambient>0.21 0.26 0.28 1</ambient><diffuse>0.33 0.38 0.40 1</diffuse></material>
        </visual>
      </link></model>
    """)
    ET.SubElement(bench, "pose").text = f"{LAYOUT.tray[0] + .05} {LAYOUT.tray[1]} 0.0875 0 0 0"
    world.append(bench)
    ET.indent(tree, space="  ")
    tree.write(output, encoding="utf-8", xml_declaration=True)


def tool_pose(site):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = site.x, site.y, site.z
    pose.orientation.x = math.cos(site.yaw / 2)
    pose.orientation.y = math.sin(site.yaw / 2)
    pose.orientation.w = 0.0
    return pose


def scene_boxes():
    def entry(name, x, y, z, width, depth, height):
        return name, to_pose(Site(x, y, z)), (width, depth, height)

    floor = LAYOUT.surface
    x, y = LAYOUT.tray
    yield entry("staging", *LAYOUT.staging, floor / 2, .500, .350, floor)
    yield entry("buffer", *LAYOUT.buffer, floor / 2, .250, .250, floor)
    yield entry("tray_bottom_and_stand", x, y, floor / 2, .424, .324, floor)
    for name, dx, dy, width, depth in (
        ("west", -.206, 0, .012, .324), ("east", .206, 0, .012, .324),
        ("south", 0, -.156, .400, .012), ("north", 0, .156, .400, .012),
    ):
        yield entry("tray_" + name, x + dx, y + dy, floor + .075, width, depth, .150)


class PandaGazebo(Gazebo):
    def __init__(self):
        super().__init__(pace=0, layout=LAYOUT)
        from moveit.client import MoveItClient

        self.robot = MoveItClient(self)
        self.robot.wait_for_services()
        self.attach_srv = self.create_client(DeleteEntity, "/palletizing/attach")
        self.detach_srv = self.create_client(DeleteEntity, "/palletizing/detach")
        for client in (self.attach_srv, self.detach_srv):
            if not client.wait_for_service(timeout_sec=15):
                raise RuntimeError(f"Gazebo grasp service unavailable: {client.srv_name}")
        self.robot.apply_boxes(tuple(scene_boxes()))
        self.motion_count = 0
        self.flange_errors = []
        self.grasps = []
        self.arrived_sites = {}
        self.checked_alignments = {}
        self.unreachable_targets = 0

    def check_occupancy(self, placed):
        self.arrived_sites.clear()
        self.checked_alignments.clear()
        measurements = {}
        observed = []
        for entry in placed:
            measured = status_of(entry, self.state(entry.item.id).pose, 0.0, self.layout)
            if not measured["settled"] or abs(measured["yaw_error_deg"]) > 10:
                raise RuntimeError(f"{entry.item.id} is no longer settled in a usable packing pose")
            measurements[entry.item.id] = measured
            dx, dy, _ = measured["error_mm"]
            if math.hypot(dx, dy) > 2.0:
                entry = replace(entry, x=round(entry.x + dx), y=round(entry.y + dy))
            observed.append(entry)
        if violations := rules_from_measurements(placed, measurements, self.layout):
            raise RuntimeError(f"current tray violates label rules: {violations}")
        return observed

    def can_transfer(self, item, destination):
        source = self.arrived_sites.get(item.id)
        if source is None:
            source = to_site(self.state(item.id).pose)
            self.arrived_sites[item.id] = source
        try:
            alignment = self.alignment(source, destination, item.dimensions[2] * MM)
        except UnreachableTransfer:
            self.unreachable_targets += 1
            return False
        self.checked_alignments[item.id, destination] = alignment
        return True

    def flange_site(self):
        pose = self.state(WRIST_ENTITY).pose
        q = pose.orientation
        wrist = to_site(pose)
        return Site(
            wrist.x + WRIST_TO_FLANGE * 2 * (q.x * q.z + q.w * q.y),
            wrist.y + WRIST_TO_FLANGE * 2 * (q.y * q.z - q.w * q.x),
            wrist.z + WRIST_TO_FLANGE * (1 - 2 * (q.x**2 + q.y**2)),
            wrist.yaw,
        )

    def go(self, phase, site, *, vertical=False):
        try:
            pose = tool_pose(site)
            if vertical:
                result = self.robot.cartesian_move([pose])
            else:
                result = self.robot.move_pose(pose)
            if result is False:
                raise RuntimeError("MoveIt did not complete its trajectory")
        except Exception as exc:
            raise RuntimeError(
                f"{phase} at ({site.x:.3f}, {site.y:.3f}, {site.z:.3f}) m: {exc}"
            ) from exc
        self.motion_count += 1
        self.wait_sim(.04)
        measured = self.flange_site()
        position_error = math.dist((site.x, site.y, site.z), (measured.x, measured.y, measured.z))
        yaw_error = abs(math.remainder(site.yaw - measured.yaw, 2 * math.pi))
        self.flange_errors.append({
            "phase": phase, "position_error_mm": round(position_error / MM, 3),
            "yaw_error_deg": round(math.degrees(yaw_error), 3),
        })
        if position_error > .008 or yaw_error > math.radians(5):
            raise RuntimeError(f"{phase} measured Gazebo flange error {position_error / MM:.1f} mm, "
                               f"{math.degrees(yaw_error):.1f}°; target={site}; measured={measured}")

    def alignment(self, source, destination, height):
        # A round top tool can approach at any yaw. Check both ends before grasping.
        clearance = self.layout.surface + BIN_HEIGHT * MM + height + TOOL_TIP + 0.018
        pick = replace(source, z=source.z + height / 2 + TOOL_TIP + GRASP_GAP)
        for angle in WRIST_ANGLES:
            angled_pick = replace(pick, yaw=pick.yaw + angle)
            above_pick = replace(angled_pick, z=max(clearance, pick.z + .032))
            if not all(next(self.robot.ik_candidates(tool_pose(goal)), None) is not None
                       for goal in (angled_pick, above_pick)):
                continue
            for gap in RELEASE_GAPS:
                place = replace(destination, z=destination.z + height / 2 + TOOL_TIP + GRASP_GAP + gap,
                                yaw=destination.yaw + angle)
                above_place = replace(place, z=max(clearance, place.z + .032))
                if all(next(self.robot.ik_candidates(tool_pose(goal)), None) is not None
                       for goal in (place, above_place)):
                    return angled_pick, above_pick, gap, clearance
        raise UnreachableTransfer(f"no collision-free tool yaw for pick at ({source.x:.3f}, {source.y:.3f}) "
                                  f"and place at ({destination.x:.3f}, {destination.y:.3f})")

    def transfer(self, item, destination):
        source = to_site(self.state(item.id).pose)
        height = item.dimensions[2] * MM
        checked = self.checked_alignments.get((item.id, destination))
        earlier = self.arrived_sites.get(item.id)
        if earlier is not None and (
            math.dist((source.x, source.y, source.z), (earlier.x, earlier.y, earlier.z)) > .002
            or abs(math.remainder(source.yaw - earlier.yaw, 2 * math.pi)) > math.radians(2)
        ):
            checked = None
        pick, above_pick, release_gap, clearance = checked or self.alignment(source, destination, height)
        self.go("approach_pick", above_pick)
        self.go("descend_pick", pick, vertical=True)
        self.wait_sim(.05)
        body = to_site(self.state(item.id).pose)
        hand = self.flange_site()
        self.request(self.attach_srv, DeleteEntity.Request(name=item.id))
        self.go("lift_with_payload", above_pick, vertical=True)
        lifted_body = to_site(self.state(item.id).pose)
        lifted = lifted_body.z - body.z
        if lifted < .020:
            raise RuntimeError(f"attached parcel only lifted {lifted:.3f} m")

        yaw_change = math.remainder(destination.yaw - body.yaw, 2 * math.pi)
        dx, dy, dz = body.x - hand.x, body.y - hand.y, body.z - hand.z
        c, s = math.cos(yaw_change), math.sin(yaw_change)
        place = Site(destination.x - c * dx + s * dy,
                     destination.y - s * dx - c * dy,
                     destination.z + release_gap - dz,
                     pick.yaw + yaw_change)
        above_place = replace(place, z=max(clearance, place.z + .032))
        self.go("carry_above_destination", above_place, vertical=True)
        above_body = to_site(self.state(item.id).pose)
        self.go("descend_place", place, vertical=True)
        self.wait_sim(.05)
        carried = to_site(self.state(item.id).pose)
        release_xy_error = math.hypot(carried.x - destination.x, carried.y - destination.y)
        release_z_error = abs(carried.z - destination.z - release_gap)
        if release_xy_error > .012 or release_z_error > .012:
            final_hand = self.flange_site()
            raise RuntimeError(f"payload release target error {release_xy_error / MM:.1f} mm XY, "
                               f"{release_z_error / MM:.1f} mm Z; attach body={body}, hand={hand}; "
                               f"lifted={lifted_body}, above={above_body}, lowered={carried}; "
                               f"final hand={final_hand}, target={place}")
        self.request(self.detach_srv, DeleteEntity.Request(name=item.id))
        self.go("retreat_after_release", above_place, vertical=True)
        self.wait_sim(.15)
        self.grasps.append({
            "item": item.id, "lift_mm": round(lifted / MM, 2),
            "release_gap_mm": round(release_gap / MM, 2),
            "release_xy_error_mm": round(release_xy_error / MM, 2),
            "release_z_error_mm": round(release_z_error / MM, 2),
        })

    def before_slide(self):
        try:
            result = self.robot.move_joints(READY)
            if result is False:
                raise RuntimeError("MoveIt did not reach the parked pose")
        except Exception as exc:
            raise RuntimeError(str(exc)) from exc
        self.motion_count += 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prepare-world", type=Path, help=argparse.SUPPRESS)
    parser.add_argument("--fast-world", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--mission", choices=("base", "challenge"), default="base")
    parser.add_argument("--seed", type=int, help="replay a specific arrival order; omitted chooses a fresh seed")
    parser.add_argument("--batch-size", type=int, choices=(1, 3),
                        help="fixed arrivals per batch; omitted uses 4 to 6")
    parser.add_argument("--shuffle-labels", action="store_true")
    parser.add_argument("--fixed-labels", dest="shuffle_labels", action="store_false", help=argparse.SUPPRESS)
    parser.add_argument("--limit", type=int, help="stop after this many physical transfers for a smoke test")
    parser.add_argument("--arrival-delay", type=float, default=0.35, help="simulation seconds between arrivals")
    parser.add_argument("--result", type=Path)
    args = parser.parse_args()
    if args.prepare_world:
        write_world(Path(__file__).resolve().parents[1] / "palletizing.world", args.prepare_world,
                    fast=args.fast_world)
        return 0
    if args.limit is not None and args.limit <= 0:
        parser.error("--limit must be positive")
    if not math.isfinite(args.arrival_delay) or args.arrival_delay < 0:
        parser.error("--arrival-delay must be finite and nonnegative")
    if args.seed is None:
        args.seed = randbits(63)
    print(f"Arrival seed: {args.seed}; batch size: {args.batch_size or '4–6'}", flush=True)
    suffix = "_fixed" if not args.shuffle_labels else ""
    if args.batch_size is not None:
        suffix += f"_batch{args.batch_size}"
    if args.limit is not None:
        suffix += f"_limit{args.limit}"
    output = args.result or Path(f"results/panda_{args.mission}_{args.seed}{suffix}.json")
    arrivals = iter_batches(args.mission, args.seed, shuffle_labels=args.shuffle_labels,
                           batch_size=args.batch_size)
    rclpy.init()
    client = PandaGazebo()
    try:
        result = run(client, arrivals, args, max_transfers=args.limit)
        result.update(robot="Panda", planner="MoveIt 2", executed_ros_trajectories=client.motion_count,
                      moveit_trajectories=client.robot.motions,
                      gazebo_flange_errors=client.flange_errors, gazebo_suction_grasps=client.grasps,
                      rejected_moveit_targets=client.unreachable_targets, tool_tip_offset_m=TOOL_TIP)
    finally:
        client.destroy_node()
        rclpy.shutdown()
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(result, indent=2) + "\n")
    print(f'Panda: {result["stable_after_slide"]} objects stable after '
          f'{result["tray_travel_mm"]:.2f} mm slide; {result["executed_ros_trajectories"]} '
          f'executed MoveIt trajectories; report {output}', flush=True)
    return 0 if result["success"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
