"""Build the static, photo-based cell preview. Linear dimensions are in metres."""

import math
from pathlib import Path
from tempfile import NamedTemporaryFile
from xml.etree import ElementTree as ET

from build_cell import (
    MM, PLATE_THICKNESS, ROOT, SLOT_ANGLES, SLOT_RADIUS, STL, TURNTABLE_XY,
    ZERO, box, link_geometry, load_cell, mesh, mounted_link, vec,
)


PARTS = STL / "turntable"
BASE = PARTS / "TalkFile_Y-type_Rotary_Inspection_Table_Base_ASM.stl_1314.stl"
CARRIER = PARTS / "TalkFile_Y-type_Rotary_Inspection_Table_Y-Structure_ASM.stl_1783.stl"
PLATE = PARTS / "TalkFile_Circular_Inspection_Plate.stl_7556.stl"
TOP_BRACKET = STL / "camera" / "TalkFile_D435_TOP_BRK.STL_9663.stl"
OUTPUT = ROOT / "photo_cell.urdf"
CAMERAS = ("d435_supply", "d435_carousel_overview", "d435_side_label", "d435_pallet")
METAL = (0.72, 0.76, 0.78, 1.0)
DARK = (0.19, 0.23, 0.26, 1.0)

# Table CAD and reported profile dimensions. Interpret 980 mm as the front-to-rear post centres.
TABLE_X, TABLE_Y = 1.200, 1.050
PROFILE = 0.020
END_TIE = 0.110
RAIL_X = (END_TIE - PROFILE) / 2
POST_SPACING = 0.980
POST_Y = POST_SPACING / 2
RAIL_HEIGHT = 0.900
BASE_SIDE = 0.250  # Square at the underside plane in the base STL.
SURFACE_Z = 0.130  # Old layout estimate, pending the mounted plate height.
MAT_SIZE = (.380, .500, .0015)


def mount_joint(robot, child):
    joint = robot.find(f"joint/child[@link='{child}']/..")
    if joint is None:
        raise ValueError(f"Missing joint for {child}")
    return joint


def move_fixed_joint(robot, child, xyz, *, parent=None, rpy=None):
    joint = mount_joint(robot, child)
    if parent is not None:
        joint.find("parent").set("link", parent)
    joint.find("origin").set("xyz", vec(xyz))
    if rpy is not None:
        joint.find("origin").set("rpy", vec(rpy))


def center_from_measured_corner(distances, size):
    """Convert tape distances from the Panda-side table corner to a tabletop-centred pose."""
    return tuple(table_span / 2 - gap - item_span / 2
                 for table_span, gap, item_span in zip((TABLE_X, TABLE_Y), distances, size))


def keep_physical_equipment(robot):
    names = {"world", "cell_table", "tabletop", "supply_board", "output_pallet",
             "pallet_stacking_surface"}
    for camera in CAMERAS:
        names.update((camera, camera + "_optical_frame", camera + "_color_optical_frame"))
    for item in list(robot):
        if item.tag not in ("link", "joint"):
            continue
        name = item.get("name") if item.tag == "link" else item.find("child").get("link")
        if name not in names and not name.startswith(("nero_", "panda_")):
            robot.remove(item)

    # Move each base by the same displacement as its plate to retain the CAD bolt offsets.
    for plate, base, corner, size in (
        ("panda_mount_plate", "panda_link0", (.030, .200), (.260, .210)),
        ("nero_mount_plate", "nero_base_link", (.971, .300), (.150, .150)),
    ):
        x, y, z = map(float, mount_joint(robot, plate).find("origin").get("xyz").split())
        base_x, base_y, base_z = map(
            float, mount_joint(robot, base).find("origin").get("xyz").split())
        center_x, center_y = center_from_measured_corner(corner, size)
        move_fixed_joint(robot, plate, (center_x, center_y, z))
        move_fixed_joint(robot, base, (base_x + center_x - x, base_y + center_y - y, base_z))

    mat = robot.find("link[@name='supply_board']")
    for shape in mat.iter("box"):
        shape.set("size", vec(MAT_SIZE))
    mat.find("visual/material/color").set("rgba", vec((.12, .34, .32, 1)))
    mat_xy = center_from_measured_corner((.741, .450), MAT_SIZE[:2])
    move_fixed_joint(robot, "supply_board", (*mat_xy, MAT_SIZE[2] / 2))

    pallet_xy = center_from_measured_corner((.030, .602), (.300, .200))
    move_fixed_joint(robot, "output_pallet", (*pallet_xy, 0))
    robot.find("link[@name='output_pallet']/visual/material/color").set(
        "rgba", vec((.89, .90, .87, 1)))


def add_shape(link, shape, xyz, color, rpy=ZERO):
    link_geometry(link, "visual", shape, xyz, rpy, color)
    link[-1].find("material").set("name", f"{link.get('name')}_color_{len(link.findall('visual'))}")
    link_geometry(link, "collision", shape, xyz, rpy)


def add_inspection_table(robot):
    # Base and carrier share a CAD origin. Shift the -7 mm base underside onto the table.
    # CAD spindle rays are 0 and ±120 degrees. Rotate the assembly to the old station home.
    cad_lift = .007
    cad_rpy = (0, 0, math.pi / 2)
    base = mounted_link(robot, "turntable_base", "tabletop", (*TURNTABLE_XY, 0))
    add_shape(base, mesh(BASE, MM), (0, 0, cad_lift), DARK, cad_rpy)
    # The Panda/rear corner of the fixed base bottom, with axes parallel to the tabletop.
    mounted_link(robot, "inspection_base_corner", "turntable_base", (BASE_SIDE / 2, BASE_SIDE / 2, 0))
    hub_z = .065
    rotor = mounted_link(robot, "turntable_disk", "turntable_base", (0, 0, hub_z),
                         rotating=True, joint_name="turntable_index_joint")
    add_shape(rotor, mesh(CARRIER, MM), (0, 0, cad_lift - hub_z), METAL, cad_rpy)
    for number, (angle, station) in enumerate(zip(SLOT_ANGLES, ("input", "scan", "handoff")), 1):
        x, y = SLOT_RADIUS * math.cos(angle), SLOT_RADIUS * math.sin(angle)
        slot = f"inspection_slot_{number}"
        # Keep the slot datum at the flat plate underside. The STL has an 18 mm stem.
        mounted_link(robot, slot, "turntable_disk", (x, y, SURFACE_Z - PLATE_THICKNESS - hub_z),
                     shape=mesh(PLATE, MM), color=(.81, .63, .36, 1), geometry_z=-.018,
                     rotating=True, joint_name=f"{slot}_spin_joint")
        mounted_link(robot, f"station_{station}", "turntable_base", (x, y, SURFACE_Z))


def aim_at(xyz, target):
    # D435 body forward is +X. Its existing optical child supplies the optical-axis rotation.
    dx, dy, dz = (b - a for a, b in zip(xyz, target))
    return (0, -math.atan2(dz, math.hypot(dx, dy)), math.atan2(dy, dx))


def add_photo_gantry(robot):
    mounted_link(robot, "panda_table_corner", "tabletop", (TABLE_X / 2, TABLE_Y / 2, 0))
    mounted_link(robot, "overhead_profile", "tabletop", (0, 0, RAIL_HEIGHT))
    for side, x in (("nero", -RAIL_X), ("panda", RAIL_X)):
        mounted_link(robot, f"{side}_overhead_rail", "overhead_profile", (x, 0, 0),
                     shape=box(PROFILE, 2 * POST_Y + PROFILE, PROFILE), color=METAL)
        for end, y in (("front", -POST_Y), ("rear", POST_Y)):
            post = mounted_link(robot, f"{side}_{end}_post", "tabletop", (x, y, 0))
            height = RAIL_HEIGHT - PROFILE / 2
            add_shape(post, box(PROFILE, PROFILE, height), (0, 0, height / 2), METAL)
            add_shape(post, box(.052, .048, .070), (0, 0, .035), DARK)
    for end, y in (("front", -POST_Y), ("rear", POST_Y)):
        mounted_link(robot, f"{end}_end_tie", "overhead_profile", (0, y, -PROFILE),
                     shape=box(END_TIE, PROFILE, PROFILE), color=METAL)

    # Provisional mount positions, identified by function in the photos, pending serials.
    for name, side, camera_x, y, drop, target in (
        ("d435_supply", "nero", -.350, -.225, .085, (-.370, -.225, 0)),
        ("d435_carousel_overview", "nero", -.090, .150, .035, (*TURNTABLE_XY, SURFACE_Z)),
        ("d435_pallet", "panda", .350, -.160, .085, (.400, -.160, .040)),
    ):
        rail_x = -RAIL_X if side == "nero" else RAIL_X
        dx = camera_x - rail_x
        bracket = mounted_link(robot, name + "_bracket", side + "_overhead_rail", (0, y, 0))
        add_shape(bracket, box(PROFILE, PROFILE, drop), (0, 0, -drop / 2), METAL)
        add_shape(bracket, box(abs(dx) + PROFILE, PROFILE, PROFILE), (dx / 2, 0, -drop), METAL)
        support = bracket.get("name")
        camera_offset = (dx, 0, -drop - .022)
        camera_height = RAIL_HEIGHT + camera_offset[2]
        if name == "d435_carousel_overview":
            # Show the supplied CAD below the boom. Fastener clocking and lens pose await measurement.
            mount_z = -drop - PROFILE / 2
            cad = mounted_link(robot, "d435_top_bracket_cad", support, (dx, 0, mount_z))
            add_shape(cad, mesh(TOP_BRACKET, MM), (-.030, .030, 0), METAL, (math.pi, 0, 0))
            support = cad.get("name")
            camera_offset = (0, 0, -.052)
            camera_height = RAIL_HEIGHT + mount_z + camera_offset[2]
        move_fixed_joint(robot, name, camera_offset, parent=support,
                         rpy=aim_at((camera_x, y, camera_height), target))

    # Preview the intended horizontal sightline along -Y toward the opposite NERO upright.
    name = "d435_side_label"
    mounted_link(robot, name + "_bracket", "nero_rear_post", (0, -.025, .175),
                 shape=box(.026, .050, .020), color=DARK)
    move_fixed_joint(robot, name, (0, -.035, 0), parent=name + "_bracket",
                     rpy=(0, 0, -math.pi / 2))


def main():
    tree = load_cell()
    robot = tree.getroot()
    robot.set("name", "photo_cell")
    keep_physical_equipment(robot)
    add_inspection_table(robot)
    add_photo_gantry(robot)
    ET.indent(tree, space="  ")
    with NamedTemporaryFile(dir=OUTPUT.parent, delete=False) as temp:
        staging = Path(temp.name)
    try:
        tree.write(staging, encoding="utf-8", xml_declaration=True)
        staging.chmod(0o644)
        staging.replace(OUTPUT)
    finally:
        staging.unlink(missing_ok=True)
    print(OUTPUT)


if __name__ == "__main__":
    main()
