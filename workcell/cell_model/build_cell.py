"""Build the local URDF preview of the NERO and Panda palletizing cell."""

import argparse
import csv
import math
import struct
import tempfile
from urllib.parse import unquote, urlparse
from pathlib import Path
from xml.etree import ElementTree as ET


ROOT = Path(__file__).resolve().parent
STL = ROOT.parent / "stl"
TABLE = STL / "TalkFile_Vision_Guided_Collaborative_Robotic_System_Table.stl_8725.stl"
HOME = Path.home()
PANDA = HOME / "cobot_ws/src/moveit_resources/panda_description"
NERO = HOME / "ros2_jazzy_ws/src/agx_arm_ros/src/agx_arm_description"
D435 = Path("/opt/ros/jazzy/share/realsense2_description/meshes/d435.dae")
ZERO = (0, 0, 0)
MM = (0.001, 0.001, 0.001)
TAU = 2 * math.pi
INDEX_ANGLE = -TAU / 3
SLOT_ANGLES = (math.radians(210), math.radians(90), math.radians(-30))

# Tabletop coordinates in metres. The selected longitudinal grooves run at -0.09°.
def on_groove(x, y_at_table_center):
    return (x, y_at_table_center - x * math.tan(math.radians(0.09)))


NERO_BASE_XY = on_groove(-0.450, 0.120)
PANDA_BASE_XY = on_groove(0.405, 0.180)
TURNTABLE_XY = on_groove(0.000, 0.150)
# Heights above the tabletop. The NERO plate is 15 mm in the supplied CAD.
NERO_MOUNT_HEIGHT = 0.015
NERO_PLATE = STL / "TalkFile_nero_arm_plate.STL_5335.stl"
PANDA_MOUNT_HEIGHT = 0.016
INSPECTION_SURFACE_Z = 0.130
SWEEP_RADIUS = 0.460 / 2
PLATE_RADIUS = 0.130 / 2
SLOT_RADIUS = SWEEP_RADIUS - PLATE_RADIUS
PLATE_THICKNESS = 0.008
MAX_PARCEL_HEIGHT = 0.110  # tallest supplied object meshes
SIDE_VIEW_YAW = math.radians(22)
SIDE_VIEW_DISTANCE = 0.300
BACKDROP_DISTANCE = 0.200
BACKDROP_WIDTH = 0.220
BACKDROP_HEIGHT = 0.240
# The green rectangle accepts parcel centres. The board adds 55 mm around its perimeter.
SUPPLY_XY = (-0.385, -0.235)
BOTTOM_MIRROR_CENTER = (-0.250, -0.065, 0.037)
BOTTOM_SCAN = (-0.185, -0.115, 0.160)  # parcel bottom, kept upright
SUPPLY_PICK_SIZE = (0.280, 0.120)
SUPPLY_SIZE = tuple(span + 0.110 for span in SUPPLY_PICK_SIZE)
PALLET_XY = (0.400, -0.160)
BUFFER_XY = (0.045, -0.2325)
PALLET_SIZE = (0.300, 0.200)
BUFFER_PITCH = (0.130, 0.145)
BUFFER_SIZE = (2 * BUFFER_PITCH[0] + 0.110, BUFFER_PITCH[1] + 0.110)
BUFFER_EXTENSION_XY = (0.380, -0.345)
BUFFER_EXTENSION_SIZE = (0.250, 0.110)
BUFFER_OFFSETS = [(x, y) for y in (-BUFFER_PITCH[1] / 2, BUFFER_PITCH[1] / 2)
                  for x in (-BUFFER_PITCH[0], 0., BUFFER_PITCH[0])]
EXTENSION_OFFSETS = [(-0.070, 0.), (0.070, 0.)]
INDEPENDENT_PAD_LAYOUTS = ("freeform", "flow18")
BUFFER_LAYOUTS = ("standard8", "compact10", *INDEPENDENT_PAD_LAYOUTS)
# Physical CAD site IDs in increasing handoff–buffer–pallet centre distance.
FLOW_PAD_ORDER = (18, 17, 14, 9, 10, 16, 13, 8, 11, 3, 4, 12, 5, 7, 15, 2, 6, 1)
SUPPLY_SAMPLES = (  # offsets from the supply board centre
    ("B1", -0.134, 0.060),
    ("B5", 0.000, 0.060),
    ("B6", 0.134, 0.060),
    ("C1", -0.134, -0.060),
    ("C2", 0.000, -0.060),
    ("H1", 0.134, -0.060),
)


def vec(values):
    return " ".join(f"{value:.9g}" for value in values)


def asset_uri(path):
    path = path.absolute()
    if not path.is_file():
        raise FileNotFoundError(path)
    return path.as_uri()


def mesh(path, scale=None):
    attributes = {"filename": asset_uri(path)}
    if scale is not None:
        attributes["scale"] = vec(scale)
    return "mesh", attributes


def box(x, y, z):
    return "box", {"size": vec((x, y, z))}


def cylinder(radius, length):
    return "cylinder", {"radius": str(radius), "length": str(length)}


def joint(robot, name, parent, child, xyz=ZERO, rpy=ZERO, kind="fixed"):
    node = ET.SubElement(robot, "joint", name=name, type=kind)
    ET.SubElement(node, "parent", link=parent)
    ET.SubElement(node, "child", link=child)
    ET.SubElement(node, "origin", xyz=vec(xyz), rpy=vec(rpy))
    if kind == "continuous":
        ET.SubElement(node, "axis", xyz="0 0 1")
    return node


def link_geometry(link, section, shape, xyz=ZERO, rpy=ZERO, rgba=None):
    entry = ET.SubElement(link, section)
    ET.SubElement(entry, "origin", xyz=vec(xyz), rpy=vec(rpy))
    geometry = ET.SubElement(entry, "geometry")
    tag, attributes = shape
    ET.SubElement(geometry, tag, attributes)
    if rgba:
        name = f"{link.get('name')}_color"
        ET.SubElement(ET.SubElement(entry, "material", name=name), "color", rgba=vec(rgba))


def mounted_link(robot, name, parent, xyz=ZERO, rpy=ZERO, *, shape=None, color=None,
                 rotating=False, joint_name=None, geometry_z=0):
    link = ET.SubElement(robot, "link", name=name)
    joint(robot, joint_name or f"{name}_joint", parent, name, xyz, rpy,
          kind="continuous" if rotating else "fixed")
    if shape is not None:
        origin = (0, 0, geometry_z)
        link_geometry(link, "visual", shape, origin, rgba=color)
        link_geometry(link, "collision", shape, origin)
    return link


def stl_bounds(path):
    data = path.read_bytes()
    triangle = struct.Struct("<12fH")
    count, = struct.unpack_from("<I", data, 80)
    if count == 0 or len(data) != 84 + count * triangle.size:
        raise ValueError(f"Expected a nonempty binary STL at {path}")
    lows = [math.inf] * 3
    highs = [-math.inf] * 3
    for record in triangle.iter_unpack(memoryview(data)[84:]):
        for offset in (3, 6, 9):
            for axis, value in enumerate(record[offset:offset + 3]):
                lows[axis] = min(lows[axis], value)
                highs[axis] = max(highs[axis], value)
    return lows, highs


def add_table(robot):
    low, high = stl_bounds(TABLE)
    # The supplied table's long edge is +Y in its CAD frame and +X in the cell.
    xyz = (-(low[1] + high[1]) * 0.0005, (low[0] + high[0]) * 0.0005, -low[2] * 0.001)
    rpy = (0, 0, -math.pi / 2)
    mounted_link(robot, "cell_table", "world", xyz, rpy, shape=mesh(TABLE, MM),
                 color=(0.50, 0.56, 0.60, 1))
    mounted_link(robot, "tabletop", "world", (0, 0, (high[2] - low[2]) * 0.001))


def mount_arm(robot, model_root, descriptions, base, position, yaw, prefix=""):
    mesh_package = ET.parse(model_root / "package.xml").findtext("name")
    for description in descriptions:
        model = ET.parse(model_root / description).getroot()
        for element in model:
            if element.tag not in {"link", "joint", "material"}:
                continue
            if element.get("name") in {"world", "world_to_base_link"}:
                continue
            if element.tag in {"link", "joint"}:
                element.set("name", prefix + element.attrib["name"])
            for tag, attribute in (("parent", "link"), ("child", "link"), ("mimic", "joint")):
                for reference in element.iter(tag):
                    reference.set(attribute, prefix + reference.attrib[attribute])
            for item in element.iter("mesh"):
                package, relative = item.attrib["filename"].removeprefix("package://").split("/", 1)
                if package != mesh_package:
                    raise ValueError(f"Unexpected mesh package {package} in {description}")
                item.set("filename", asset_uri(model_root / relative))
            robot.append(element)
    joint(robot, f"{prefix + base}_mount", "tabletop", prefix + base, position, (0, 0, yaw))


def add_g2(robot):
    # AIRBOT G2 meshes and finger origins are from the local airbot_play_short.urdf.
    # The current flange spacer and angle are a visualization assumption.
    assets = ROOT / "g2_meshes"
    color = (0.74, 0.77, 0.77, 1)
    mounted_link(robot, "nero_g2_body", "nero_flange_link", (0, 0, 0.006), (0, -math.pi / 2, 0),
                 shape=mesh(assets / "base_link.STL"), color=color)
    for index, direction in ((1, -1), (2, 1)):
        name = f"nero_g2_finger_{index}"
        finger = ET.SubElement(robot, "link", name=name)
        shape = mesh(assets / f"link{index}.STL")
        link_geometry(finger, "visual", shape, rgba=color)
        link_geometry(finger, "collision", shape)
        slide = joint(robot, f"{name}_joint", "nero_g2_body", name, (0.0736, -direction * 0.05, -0.015),
                      (0, math.pi / 2, 0), kind="prismatic")
        ET.SubElement(slide, "axis", xyz=vec((0, direction, 0)))
        ET.SubElement(slide, "limit", lower="0", upper="0.034", velocity="1", effort="3")
        if index == 2:
            ET.SubElement(slide, "mimic", joint="nero_g2_finger_1_joint")
    mounted_link(robot, "nero_grasp_tcp", "nero_g2_body", (0.143, 0, 0), (0, math.pi / 2, 0))


def add_turntable(robot):
    # Screenshot-based envelopes for the fixed plate, motor, Y carrier and brackets.
    # The CAD dimensions supplied for the rotating outline and the three plates govern XY.
    metal = (0.43, 0.51, 0.54, 1)
    hub_z = INSPECTION_SURFACE_Z - 0.065
    mounted_link(robot, "turntable_base", "tabletop", (*TURNTABLE_XY, 0),
                 shape=box(0.200, 0.180, 0.008), color=metal, geometry_z=0.004)
    mounted_link(robot, "turntable_drive", "turntable_base", (0, 0, 0.008),
                 shape=box(0.060, 0.060, hub_z - 0.008), color=metal, geometry_z=(hub_z - 0.008) / 2)
    mounted_link(robot, "turntable_disk", "turntable_base", (0, 0, hub_z),
                 shape=cylinder(0.035, 0.028), color=(0.24, 0.37, 0.44, 1),
                 rotating=True, joint_name="turntable_index_joint", geometry_z=0.014)
    stations = (
        ("input", (0.15, 0.58, 0.42, 1)),
        ("scan", (0.93, 0.58, 0.20, 1)),
        ("handoff", (0.20, 0.48, 0.77, 1)),
    )
    for number, (angle, (station, color)) in enumerate(zip(SLOT_ANGLES, stations), 1):
        x, y = math.cos(angle), math.sin(angle)
        slot = f"inspection_slot_{number}"
        mounted_link(robot, f"turntable_arm_{number}", "turntable_disk",
                     (SLOT_RADIUS * x / 2, SLOT_RADIUS * y / 2, 0.014), (0, 0, angle),
                     shape=box(SLOT_RADIUS, 0.040, 0.028), color=metal)
        plate_bottom = INSPECTION_SURFACE_Z - hub_z - PLATE_THICKNESS
        mounted_link(robot, f"{slot}_drive", "turntable_disk",
                     (SLOT_RADIUS * x, SLOT_RADIUS * y, 0.004), (0, 0, angle),
                     shape=box(0.052, 0.052, plate_bottom - 0.004),
                     color=metal, geometry_z=(plate_bottom - 0.004) / 2)
        mounted_link(robot, slot, "turntable_disk", (SLOT_RADIUS * x, SLOT_RADIUS * y, plate_bottom),
                     shape=cylinder(PLATE_RADIUS, PLATE_THICKNESS), color=(0.85, 0.88, 0.90, 1),
                     rotating=True, joint_name=f"{slot}_spin_joint", geometry_z=PLATE_THICKNESS / 2)
        # Station markers stay in the cell frame while the three slots move.
        frame = mounted_link(robot, f"station_{station}", "turntable_base",
                             (SLOT_RADIUS * x, SLOT_RADIUS * y, INSPECTION_SURFACE_Z))
        link_geometry(frame, "visual", cylinder(0.017, 0.004),
                      ((PLATE_RADIUS + 0.023) * x, (PLATE_RADIUS + 0.023) * y,
                       0.002 - INSPECTION_SURFACE_Z), rgba=color)


def add_camera(robot, name, xyz, rpy, camera_asset):
    camera = mounted_link(robot, name, "tabletop", xyz, rpy)
    # This is the D435 visual and forward-X mount convention from _d435.urdf.xacro.
    origin = (0.0043, -0.0175, 0)
    link_geometry(camera, "visual", mesh(camera_asset), origin, (math.pi / 2, 0, math.pi / 2))
    link_geometry(camera, "collision", box(0.02505, 0.09, 0.025), (0, -0.0175, 0))
    mounted_link(robot, f"{name}_optical_frame", name, rpy=(-math.pi / 2, 0, -math.pi / 2))
    mounted_link(robot, f"{name}_color_optical_frame", name, (0, 0.015, 0),
                 (-math.pi / 2, 0, -math.pi / 2))


def add_camera_support(robot, name, foot_xy, bracket_xyz, foot_size=(0.054, 0.080)):
    # Adjustable stand envelopes for checking the layout. The upper arm sits above the lens.
    color = (0.32, 0.37, 0.40, 1)
    x, y = foot_xy
    bx, by, bz = bracket_xyz
    top = bz + 0.045
    foot = f"{name}_foot"
    mounted_link(robot, foot, "tabletop", (x, y, 0), shape=box(*foot_size, 0.006),
                 color=color, geometry_z=0.003)
    mounted_link(robot, f"{name}_post", foot, (0, 0, 0.006), shape=box(0.030, 0.030, top - 0.006),
                 color=color, geometry_z=(top - 0.006) / 2)
    dx, dy = bx - x, by - y
    mounted_link(robot, f"{name}_boom", foot, (dx / 2, dy / 2, top), (0, 0, math.atan2(dy, dx)),
                 shape=box(math.hypot(dx, dy), 0.024, 0.018), color=color)
    mounted_link(robot, f"{name}_bracket", foot, (dx, dy, (bz + top) / 2),
                 shape=box(0.018, 0.018, top - bz), color=color)


def main_buffer_offsets(layout):
    if layout == "standard8":
        return dict(enumerate(BUFFER_OFFSETS, 1))
    if layout != "compact10":
        raise ValueError(f"unknown buffer layout {layout}")
    # Preserve IDs 7 and 8 on the separate board and make the two new centres 9 and 10.
    return {
        slot: (x, y)
        for ids, y in (((1, 2, 9, 3), -0.0725), ((4, 5, 10, 6), 0.0725))
        for slot, x in zip(ids, (-0.138, -0.046, 0.046, 0.138))
    }


def free_buffer_sites_mm(layout="freeform"):
    with (ROOT / "buffer_positions.csv").open(newline="", encoding="utf-8") as f:
        sites = {int(row["slot"]): tuple(float(row[key]) for key in ("x_mm", "y_mm", "z_mm"))
                 for row in csv.DictReader(f)}
    if layout == "flow18":
        return {i: sites[physical_id] for i, physical_id in enumerate(FLOW_PAD_ORDER, 1)}
    return sites


def configure_buffer_layout(model, layout):
    root = model.getroot()
    if layout in INDEPENDENT_PAD_LAYOUTS:
        for el in list(root):
            name = el.get("name", "")
            if (name.startswith(("fragile_buffer", "buffer_extension", "buffer_slot_", "d435_pallet"))
                    and el.tag in ("link", "joint")):
                root.remove(el)
        for i, (x, y, z) in free_buffer_sites_mm(layout).items():
            mounted_link(root, f"buffer_slot_{i}", "tabletop", (x / 1000, y / 1000, z / 1000),
                         shape=cylinder(0.048, 0.010), geometry_z=-0.005, color=(0.85, 0.67, 0.33, 1))
        camera = root.find("link[@name='d435_supply']/visual/geometry/mesh").get("filename")
        add_camera(root, "d435_pallet", (0.205, -0.230, 0.790), (0, math.pi / 2, math.pi / 2),
                   Path(unquote(urlparse(camera).path)))
        # Keep the lens at its calibrated design position; use the front groove for the smaller foot depth.
        add_camera_support(root, "d435_pallet", on_groove(0.266, -0.480), (0.205, -0.230, 0.800),
                           foot_size=(0.060, 0.048))
        return
    offsets = main_buffer_offsets(layout)
    for number in (9, 10):
        if number not in offsets:
            for tag, name in (
                ("link", f"buffer_slot_{number}"),
                ("joint", f"buffer_slot_{number}_joint"),
            ):
                old = root.find(f"{tag}[@name='{name}']")
                if old is not None:
                    root.remove(old)
    for n, xy in offsets.items():
        name = f"buffer_slot_{n}"
        j = root.find(f"joint[@name='{name}_joint']")
        if j is None:
            frame = mounted_link(root, name, "fragile_buffer", (*xy, 0.005))
            link_geometry(frame, "visual", cylinder(0.030, 0.001), rgba=(0.54, 0.39, 0.17, 1))
        else:
            j.find("origin").set("xyz", vec((*xy, 0.005)))


def add_parcels(robot):
    mounted_link(robot, "supply_board", "tabletop", (*SUPPLY_XY, 0.005),
                 shape=box(*SUPPLY_SIZE, 0.010), color=(0.62, 0.70, 0.54, 1))
    zone = mounted_link(robot, "supply_pick_area", "supply_board", (0, 0, 0.005))
    link_geometry(zone, "visual", box(*SUPPLY_PICK_SIZE, 0.0003), (0, 0, 0.00015),
                  rgba=(0.24, 0.58, 0.40, 1))
    buffers = (("fragile_buffer", BUFFER_XY, BUFFER_SIZE, BUFFER_OFFSETS, 1),
               ("buffer_extension", BUFFER_EXTENSION_XY, BUFFER_EXTENSION_SIZE, EXTENSION_OFFSETS, 7))
    for name, center, size, offsets, first in buffers:
        mounted_link(robot, name, "tabletop", (*center, 0.005),
                     shape=box(*size, 0.01), color=(0.85, 0.67, 0.33, 1))
        for number, (x, y) in enumerate(offsets, first):
            frame = mounted_link(robot, f"buffer_slot_{number}", name, (x, y, 0.005))
            link_geometry(frame, "visual", cylinder(0.030, 0.001), rgba=(0.54, 0.39, 0.17, 1))
    pallet = STL / "pallet/pallet_full_300x200.stl"
    mounted_link(robot, "output_pallet", "tabletop", (*PALLET_XY, 0),
                 shape=mesh(pallet, MM), color=(0.32, 0.50, 0.70, 1))
    mounted_link(robot, "pallet_stacking_surface", "output_pallet", (0, 0, 0.040))
    mounted_link(robot, "sample_C1_on_carousel", "inspection_slot_1", (0, 0, PLATE_THICKNESS),
                 shape=mesh(STL / "objects/C1.stl", MM), color=(0.26, 0.73, 0.64, 1))
    sample_label = mounted_link(robot, "sample_side_label", "sample_C1_on_carousel", (0, 0, 0.040))
    # The 35 mm-wide sticker follows C1's cylindrical side at 25 mm radius.
    strips = 14
    for i in range(strips):
        angle = (i + 0.5 - strips / 2) * (0.035 / strips) / 0.025
        pos = (0.02505 * math.cos(angle), 0.02505 * math.sin(angle), 0)
        link_geometry(sample_label, "visual", box(0.0002, 0.035 / strips, 0.035), pos,
                      (0, 0, angle), rgba=(0.99, 0.95, 0.80, 1))
    colors = {"B": (0.80, 0.64, 0.44, 1), "C": (0.26, 0.73, 0.64, 1), "H": (0.50, 0.64, 0.80, 1)}
    for index, (name, x, y) in enumerate(SUPPLY_SAMPLES, 1):
        slot = f"supply_slot_{index}"
        mounted_link(robot, slot, "supply_board", (x, y, 0.005))
        mounted_link(robot, f"sample_{name}", slot, rpy=(0, 0, math.radians(-80)),
                     shape=mesh(STL / "objects" / f"{name}.stl", MM), color=colors[name[0]])


def add_side_station(robot, camera):
    scan_x, scan_y = TURNTABLE_XY[0], TURNTABLE_XY[1] + SLOT_RADIUS
    dx, dy = math.cos(SIDE_VIEW_YAW), math.sin(SIDE_VIEW_YAW)
    lens_z = INSPECTION_SURFACE_Z + MAX_PARCEL_HEIGHT / 2
    side_x, side_y = scan_x - SIDE_VIEW_DISTANCE * dx, scan_y - SIDE_VIEW_DISTANCE * dy
    add_camera(robot, "d435_side_label", (side_x, side_y, lens_z), (0, 0, SIDE_VIEW_YAW), camera)
    foot = on_groove(side_x - 0.060, 0.450)
    add_camera_support(robot, "d435_side_label", foot,
                       (side_x - 0.012 * dx, side_y - 0.012 * dy, lens_z))

    # Centre the panel on the ray from the RGB lens through the scan centre.
    lateral = -0.015 * BACKDROP_DISTANCE / SIDE_VIEW_DISTANCE
    x = scan_x + BACKDROP_DISTANCE * dx - lateral * dy
    y = scan_y + BACKDROP_DISTANCE * dy + lateral * dx
    yaw = (0, 0, SIDE_VIEW_YAW)
    panel = "inspection_backdrop"
    mounted_link(robot, panel, "tabletop", (x, y, lens_z), yaw,
                 shape=box(0.004, BACKDROP_WIDTH, BACKDROP_HEIGHT), color=(0.68, 0.68, 0.68, 1))
    # Both feet lie behind the matte face, outside the turntable's swept circle.
    post_height = lens_z - BACKDROP_HEIGHT / 2
    for name, offset in (("left", 0.080), ("right", -0.080)):
        px, py = x + 0.012 * dx - offset * dy, y + 0.012 * dy + offset * dx
        foot_link = f"{panel}_{name}_foot"
        mounted_link(robot, foot_link, "tabletop", (px, py, 0), yaw,
                     shape=box(0.045, 0.025, 0.006), color=(0.34, 0.38, 0.4, 1), geometry_z=0.003)
        mounted_link(robot, f"{panel}_{name}_post", foot_link, (-0.008, 0, 0.006),
                     shape=box(0.012, 0.014, post_height + 0.010), color=(0.34, 0.38, 0.4, 1),
                     geometry_z=(post_height + 0.010) / 2)


def add_camera_set(robot, camera):
    down = math.pi / 2
    supply_z = 0.635
    add_camera(robot, "d435_supply", (*SUPPLY_XY, supply_z), (0, down, down), camera)
    add_camera_support(robot, "d435_supply", on_groove(SUPPLY_XY[0], -0.450), (*SUPPLY_XY, supply_z + 0.010))
    # The mirror normal bisects the directions to the supply RGB lens and to the upright parcel.
    mx, my, mz = BOTTOM_MIRROR_CENTER
    ray = (SUPPLY_XY[0] - 0.015 - mx, SUPPLY_XY[1] - my, supply_z - mz)
    target = tuple(v - m for v, m in zip(BOTTOM_SCAN, BOTTOM_MIRROR_CENTER))
    nx, ny, nz = (a / math.dist(ray, ZERO) + b / math.dist(target, ZERO) for a, b in zip(ray, target))
    normal_length = math.sqrt(nx * nx + ny * ny + nz * nz)
    nx, ny, nz = nx / normal_length, ny / normal_length, nz / normal_length
    pitch = math.atan2(nx, nz)
    roll = -math.asin(ny)
    mount = mounted_link(robot, "bottom_mirror_mount", "tabletop", (mx, my, 0),
                         shape=box(0.042, 0.038, 0.025), geometry_z=0.0125, color=(0.34, 0.38, 0.4, 1))
    mounted_link(robot, "bottom_mirror_seat", mount.get("name"), (0, 0, mz), (roll, pitch, 0),
                 shape=box(0.018, 0.018, 0.012), geometry_z=-0.009, color=(0.34, 0.38, 0.4, 1))
    mounted_link(robot, "bottom_mirror", mount.get("name"), (0, 0, mz), (roll, pitch, 0),
                 shape=box(0.100, 0.090, 0.003), geometry_z=-0.0015, color=(0.68, 0.82, 0.88, 1))
    mounted_link(robot, "bottom_inspection", "tabletop", BOTTOM_SCAN)
    rotor_x, rotor_y = TURNTABLE_XY
    add_side_station(robot, camera)

    # Worst-case top silhouette from all 13 local parcel meshes; include 20 mm at the image edges.
    tan_v = math.tan(math.radians(39 / 2))
    gap = max((SWEEP_RADIUS + 0.020) / tan_v,
              MAX_PARCEL_HEIGHT + (SLOT_RADIUS + 0.04721 + 0.020) / tan_v)
    overview_z = math.ceil((INSPECTION_SURFACE_Z + gap) * 100) / 100
    add_camera(robot, "d435_carousel_overview", (*TURNTABLE_XY, overview_z), (0, down, 0), camera)
    add_camera_support(robot, "d435_carousel_overview", on_groove(rotor_x, 0.450),
                       (*TURNTABLE_XY, overview_z + 0.010))

    surfaces = ((PALLET_XY, PALLET_SIZE), (BUFFER_XY, BUFFER_SIZE), (BUFFER_EXTENSION_XY, BUFFER_EXTENSION_SIZE))
    low = tuple(min(center[i] - size[i] / 2 for center, size in surfaces) for i in (0, 1))
    high = tuple(max(center[i] + size[i] / 2 for center, size in surfaces) for i in (0, 1))
    spans = tuple(a - b for a, b in zip(high, low))
    wide_x = spans[0] >= spans[1]
    fields = (66, 39) if wide_x else (39, 66)
    # The nominal RGB optical centre is displaced 15 mm along the wide image axis.
    gap = max((span / 2 + 0.020 + (0.015 if fov == 66 else 0)) / math.tan(math.radians(fov / 2))
              for span, fov in zip(spans, fields))
    # Aim at both work surfaces and preserve the frame at 150 mm above the pallet deck.
    xy = tuple(round((a + b) / 2, 3) for a, b in zip(high, low))
    z = round(0.040 + 0.150 + gap + 0.015, 3)
    add_camera(robot, "d435_pallet", (*xy, z), (0, down, down if wide_x else 0), camera)
    add_camera_support(robot, "d435_pallet", on_groove(xy[0], -0.450), (*xy, z + 0.010))


def build(panda, nero, camera):
    robot = ET.Element("robot", name="palletizing_cell")
    ET.SubElement(robot, "link", name="world")
    add_table(robot)
    metal = (0.46, 0.48, 0.50, 1)
    mounted_link(robot, "panda_mount_plate", "tabletop", (PANDA_BASE_XY[0] + 0.040, PANDA_BASE_XY[1], 0),
                 shape=box(0.260, 0.210, PANDA_MOUNT_HEIGHT), color=metal, geometry_z=PANDA_MOUNT_HEIGHT / 2)
    # The vendor base has the centre of its 70 mm bolt square 5 mm behind the base origin.
    plate = mounted_link(robot, "nero_mount_plate", "tabletop", (NERO_BASE_XY[0] - 0.005, NERO_BASE_XY[1], 0))
    # The four long slots have their counterbores on the CAD Z=0 face, facing up on the table.
    cad_origin = (-0.075, 0.075, NERO_MOUNT_HEIGHT)
    for tag in ("visual", "collision"):
        link_geometry(plate, tag, mesh(NERO_PLATE, MM), cad_origin, (math.pi, 0, 0),
                      metal if tag == "visual" else None)
    mount_arm(robot, panda, ("urdf/panda.urdf",), "panda_link0", (*PANDA_BASE_XY, PANDA_MOUNT_HEIGHT), math.pi)
    mounted_link(robot, "panda_grasp_tcp", "panda_hand", (0, 0, 0.1034))
    nero_files = ("nero_description.urdf", "nero_with_flange_description.xacro")
    mount_arm(robot, nero, tuple(f"agx_arm_urdf/nero/urdf/{file}" for file in nero_files),
              "base_link", (*NERO_BASE_XY, NERO_MOUNT_HEIGHT), 0, "nero_")
    add_g2(robot)
    add_turntable(robot)
    add_parcels(robot)
    add_camera_set(robot, camera)
    ET.indent(robot, space="  ")
    return ET.ElementTree(robot)


# Dimensions for the proposed removable tip. The actual adapter datum requires a workshop measurement.
PANDA_TIP_LENGTH_MM = 60.0
PANDA_TIP_MOUNT_Z = 0.036
PANDA_PAD_FROM_END = 0.003


def retained_finger_mesh(source, destination, mount_z):
    """Keep the stock finger up to the provisional mounting plane, including the cut face."""
    import vtk

    if destination.is_file() and destination.stat().st_mtime_ns >= source.stat().st_mtime_ns:
        low, high = stl_bounds(destination)
        if low[2] < mount_z and abs(high[2] - mount_z) < 1e-6:
            return destination
    reader = vtk.vtkSTLReader()
    reader.SetFileName(str(source))
    plane = vtk.vtkPlane()
    plane.SetOrigin(0, 0, mount_z)
    plane.SetNormal(0, 0, -1)
    planes = vtk.vtkPlaneCollection()
    planes.AddItem(plane)
    clip = vtk.vtkClipClosedSurface()
    clip.SetInputConnection(reader.GetOutputPort())
    clip.SetClippingPlanes(planes)
    clip.GenerateFacesOn()
    clip.Update()
    bounds = clip.GetOutput().GetBounds()
    if not (bounds[4] < mount_z and abs(bounds[5] - mount_z) < 1e-6):
        raise ValueError("stock finger clipping plane mismatch")
    with tempfile.NamedTemporaryFile(dir=ROOT, suffix=".stl", delete=False) as tmp:
        scratch = Path(tmp.name)
    try:
        writer = vtk.vtkSTLWriter()
        writer.SetInputConnection(clip.GetOutputPort())
        writer.SetFileTypeToBinary()
        writer.SetFileName(str(scratch))
        if writer.Write() != 1:
            raise OSError("could not write retained finger STL")
        scratch.chmod(0o644)
        if not destination.exists() or scratch.read_bytes() != destination.read_bytes():
            scratch.replace(destination)
    finally:
        scratch.unlink(missing_ok=True)
    return destination


def set_panda_tip(model, length_mm):
    """Set tip length from the provisional finger mounting face. Zero selects the complete stock fingers."""
    if not math.isfinite(length_mm) or length_mm < 0:
        raise ValueError("panda_tip_mm must be finite and nonnegative")
    length = length_mm * 0.001
    hand = model.find("link[@name='panda_hand']/visual/geometry/mesh")
    mesh_dir = Path(unquote(urlparse(hand.get("filename")).path)).parents[1]
    original = {"visual": mesh_dir / "visual/finger.dae", "collision": mesh_dir / "collision/finger.stl"}
    base_mesh = (
        retained_finger_mesh(original["collision"], ROOT / "panda_finger_mount.stl", PANDA_TIP_MOUNT_Z)
        if length
        else None
    )
    joint_z = float(model.find("joint[@name='panda_finger_joint1']/origin").get("xyz").split()[2])
    # The virtual grip point lies 3 mm behind the end of the proposed contact face.
    contact_z = joint_z + PANDA_TIP_MOUNT_Z + length - min(PANDA_PAD_FROM_END, length / 2)
    model.find("joint[@name='panda_grasp_tcp_joint']/origin").set(
        "xyz", vec((0, 0, contact_z if length else 0.1034))
    )
    for name, sign in (("panda_leftfinger", 1), ("panda_rightfinger", -1)):
        finger = model.find(f"link[@name='{name}']")
        for old in list(finger):
            if old.get("name") in ("replacement_visual", "replacement_collision"):
                finger.remove(old)
        for section in ("visual", "collision"):
            finger.find(f"{section}/geometry/mesh").set(
                "filename", asset_uri(base_mesh or original[section])
            )
            if length:
                # A 12 × 4 mm section and a centred 6 mm distal contact zone are design assumptions.
                shape = box(0.012, 0.004, length)
                xyz = (0, sign * 0.002, PANDA_TIP_MOUNT_Z + length / 2)
                attr = {"rgba": (0.20, 0.53, 0.57, 1)} if section == "visual" else {}
                link_geometry(finger, section, shape, xyz, **attr)
                finger[-1].set("name", "replacement_" + section)


def set_nero_tip(model, length_mm=60.0, offset_mm=8.0):
    """Replace the distal G2 mesh on each slider. The outward pad offset is per jaw."""
    if any(not math.isfinite(v) or v < 0 for v in (length_mm, offset_mm)):
        raise ValueError("tip length and face offset must be finite and nonnegative")
    length, offset = length_mm * 0.001, offset_mm * 0.001
    mount_z = 0.036  # From each G2 finger frame, pending measurement of the tip screw datum.
    for index, sign in ((1, -1), (2, 1)):
        link = model.find(f"link[@name='nero_g2_finger_{index}']")
        for old in list(link):
            if old.get("name") in ("replacement_visual", "replacement_collision"):
                link.remove(old)
        stock = ROOT / "g2_meshes" / f"link{index}.STL"
        base = (
            retained_finger_mesh(stock, ROOT / f"nero_finger_{index}_mount.stl", mount_z)
            if length
            else stock
        )
        for section in ("visual", "collision"):
            link.find(f"{section}/geometry/mesh").set("filename", asset_uri(base))
            if length:
                # At zero travel the slider origin is 50 mm from the centre in this mesh frame.
                xyz = (-0.015, sign * (0.050 + offset + 0.002), mount_z + length / 2)
                attr = {"rgba": (0.20, 0.53, 0.57, 1)} if section == "visual" else {}
                link_geometry(link, section, box(0.012, 0.004, length), xyz, **attr)
                link[-1].set("name", "replacement_" + section)
    tcp_x = 0.0736 + mount_z + length - min(0.003, length / 2) if length else 0.143
    model.find("joint[@name='nero_grasp_tcp_joint']/origin").set("xyz", vec((tcp_x, 0, 0)))


def g2_face_offset(model):
    pad = model.find("link[@name='nero_g2_finger_1']/collision[@name='replacement_collision']")
    if pad is None:
        return 0.0
    y = abs(float(pad.find("origin").get("xyz").split()[1]))
    half_thickness = float(pad.find("geometry/box").get("size").split()[1]) / 2
    slider_y = abs(
        float(model.find("joint[@name='nero_g2_finger_1_joint']/origin").get("xyz").split()[1])
    )
    return y - slider_y - half_thickness


def load_cell(tip_mm=None, buffer_layout=None):
    model = ET.parse(ROOT / "palletizing_cell.urdf")
    if tip_mm is not None:
        set_panda_tip(model, tip_mm)
    if buffer_layout is not None:
        configure_buffer_layout(model, buffer_layout)
    return model


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--panda-description", type=Path, default=PANDA)
    parser.add_argument("--nero-description", type=Path, default=NERO)
    parser.add_argument("--camera-mesh", type=Path, default=D435)
    parser.add_argument("--output", type=Path, default=ROOT / "palletizing_cell.urdf")
    parser.add_argument(
        "--panda-tip-mm",
        type=float,
        default=PANDA_TIP_LENGTH_MM,
        help="Replacement length from the provisional Panda tip mount, in mm. Zero selects stock.",
    )
    parser.add_argument(
        "--nero-tip-mm",
        type=float,
        default=60.0,
        help="G2 tip length from the provisional mount; zero selects stock.",
    )
    parser.add_argument(
        "--nero-pad-offset-mm", type=float, default=8.0, help="Outward face offset per G2 jaw."
    )
    args = parser.parse_args()
    tree = build(args.panda_description, args.nero_description, args.camera_mesh)
    set_panda_tip(tree, args.panda_tip_mm)
    set_nero_tip(tree, args.nero_tip_mm, args.nero_pad_offset_mm)
    ET.indent(tree, space="  ")
    tree.write(args.output, encoding="utf-8", xml_declaration=True)
    print(args.output)


if __name__ == "__main__":
    main()
