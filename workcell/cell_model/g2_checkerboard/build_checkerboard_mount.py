"""Generate the checkerboard carrier and G2 jaw adapters for a CAD fit check.

Run with Python and manifold3d installed. All dimensions and STL coordinates are mm.
The adapter uses the archived g2_right_link.STL right-jaw interface. Confirm the
attachment face, fastener axes and screw engagement on the physical jaw.
"""

import math
import struct
from pathlib import Path

from manifold3d import CrossSection, Error, JoinType, Manifold


OUTPUT = Path(__file__).resolve().parent
PLATE_WIDTH, PLATE_HEIGHT = 220.0, 170.0
PLATE_FACE = 2.0
PLATE_BOSS_TOP = 6.0
PLATE_HOLES = tuple((x, y) for x in (-19.0, 19.0) for y in (-14.0, 14.0))
PLATE_CLEARANCE = 3.5

# Looking straight at the G2 right jaw, relative to its 49 × 13 mm carriage face centre.
G2_HOLES = tuple((x, y) for x in (-4.5, 4.5) for y in (-4.0, 4.0))
G2_OUTER_LOCATORS = ((-15.0, 0), (15.0, 0))
G2_ADAPTER_HEIGHT = 8.0
G2_HEAD_SEAT = 5.0  # 3 mm of effective mating material beyond the screw head seat.
G2_DUAL_JAW_CENTRES = (-27.22, 27.22)  # Bare jaw face centres at q=10 mm per jaw.
G2_DUAL_SLOT_TRAVEL = 1.0  # Left side can float ±1 mm before the screws are tightened.
G2_DUAL_BRIDGE_FILENAME = "g2_dual_jaw_bridge_54p44_cad_trial.stl"


def box(width, height, thickness, z, x=0, y=0):
    return Manifold.cube((width, height, thickness)).translate(
        (x - width / 2, y - height / 2, z))


def rounded_profile(width, height, radius):
    inner = CrossSection.square((width - 2 * radius, height - 2 * radius), center=True)
    return inner.offset(radius, JoinType.Round, quality=32)


def round_hole(x, y, z_bottom, z_top, diameter):
    return Manifold.cylinder(z_top - z_bottom, diameter / 2, quality=48).translate((x, y, z_bottom))


def linear_hole(x, y, z_bottom, z_top, diameter, travel):
    if not travel:
        return round_hole(x, y, z_bottom, z_top, diameter)
    opening = CrossSection.circle(diameter / 2, quality=48)
    slot = CrossSection.batch_hull([opening.translate((-travel, 0)), opening.translate((travel, 0))])
    return slot.extrude(z_top - z_bottom).translate((x, y, z_bottom))


def faceplate():
    outer = rounded_profile(PLATE_WIDTH, PLATE_HEIGHT, 3)
    rim_profile = outer - rounded_profile(PLATE_WIDTH - 8, PLATE_HEIGHT - 8, 2)
    plate = outer.extrude(PLATE_FACE)
    plate += rim_profile.extrude(3.2).translate((0, 0, PLATE_FACE))
    for x in (-68, 0, 68):
        plate += box(3.2, PLATE_HEIGHT - 6, 3.2, PLATE_FACE, x=x)
    for y in (-40, 0, 40):
        plate += box(PLATE_WIDTH - 6, 3.2, 3.2, PLATE_FACE, y=y)
    plate += rounded_profile(58, 46, 3).extrude(PLATE_BOSS_TOP - PLATE_FACE).translate(
        (0, 0, PLATE_FACE))

    for x, y in PLATE_HOLES:
        plate -= round_hole(x, y, -1, PLATE_BOSS_TOP + 1, PLATE_CLEARANCE)
        # Flush M3 flat-head pocket from the paper side, 90° included angle.
        countersink = Manifold.cylinder(2.75, 4.5, PLATE_CLEARANCE / 2, quality=48)
        plate -= countersink.translate((x, y, -1))
    return plate


def g2_adapter():
    # The z=0 side mates to the plate. The raised pad at z=8 faces the jaw.
    adapter = rounded_profile(54, 42, 3).extrude(5.5)
    adapter += box(48.8, 12.8, G2_ADAPTER_HEIGHT - 5.5, 5.5)
    for x, y in PLATE_HOLES:
        adapter -= round_hole(x, y, -1, G2_ADAPTER_HEIGHT + 1, PLATE_CLEARANCE)
    for x, y in G2_HOLES:
        adapter -= round_hole(x, y, -1, G2_ADAPTER_HEIGHT + 1, 3.4)
        adapter -= round_hole(x, y, -1, G2_HEAD_SEAT, 6.3)
    for x, y in G2_OUTER_LOCATORS:
        adapter -= round_hole(x, y, -1, G2_ADAPTER_HEIGHT + 1, 6.5)
    return adapter


def g2_dual_jaw_bridge():
    """One bridge with centred jaws. Use only while the G2 opening is locked for calibration."""
    base_height = 5.5
    bridge = rounded_profile(76, 52, 3).extrude(base_height)
    for centre in G2_DUAL_JAW_CENTRES:
        # Clearance outside the 13 mm jaw face leaves a 1 mm rim at the end of the left slots.
        bridge += box(15.4, 48.8, G2_ADAPTER_HEIGHT - base_height, base_height, x=centre)

    # Keep the board pattern; preload standard M3 hex nuts into recesses from the jaw side.
    # Put the flats normal to the spacing axis to leave wall next to the locator slots.
    nut_flat = 5.8
    nut_floor = 3.0
    nut_pocket = Manifold.cylinder(G2_ADAPTER_HEIGHT + 1 - nut_floor,
                                   nut_flat / math.sqrt(3), quality=6).rotate((0, 0, 30))
    for x, y in PLATE_HOLES:
        bridge -= round_hole(x, y, -1, G2_ADAPTER_HEIGHT + 1, PLATE_CLEARANCE)
        bridge -= nut_pocket.translate((x, y, nut_floor))

    # The original yawed pattern swaps its axes in the bridge frame.
    # The right jaw is the datum; the left slots take up small spacing variation.
    for centre in G2_DUAL_JAW_CENTRES:
        travel = G2_DUAL_SLOT_TRAVEL if centre < 0 else 0
        for lateral, axial in G2_HOLES:
            bridge -= linear_hole(centre + axial, lateral, -1, G2_ADAPTER_HEIGHT + 1, 3.4, travel)
            if not travel:
                bridge -= round_hole(centre + axial, lateral, -1, G2_HEAD_SEAT, 6.3)
        if travel:
            # One head recess per row keeps the adjusted head positions on a level seat.
            for lateral in (-4.5, 4.5):
                bridge -= linear_hole(centre, lateral, -1, G2_HEAD_SEAT, 6.3, 4.0 + travel)
        for lateral, _ in G2_OUTER_LOCATORS:
            bridge -= linear_hole(centre, lateral, -1, G2_ADAPTER_HEIGHT + 1, 6.5, travel)
    return bridge


def write_stl(solid, path):
    if solid.status() != Error.NoError or solid.is_empty() or len(solid.decompose()) != 1:
        raise ValueError(f"{path.name} must be one closed solid: {solid.status()}")
    mesh = solid.to_mesh()
    vertices = mesh.vert_properties[:, :3]
    record = struct.Struct("<12fH")
    triangles = mesh.tri_verts
    with path.open("wb") as output:
        output.write(path.stem.encode("ascii").ljust(80, b" "))
        output.write(struct.pack("<I", len(triangles)))
        for a, b, c in vertices[triangles].astype(float):
            u, v = b - a, c - a
            norm = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2],
                    u[0] * v[1] - u[1] * v[0])
            length = math.hypot(*norm)
            output.write(record.pack(*(n / length for n in norm), *a, *b, *c, 0))
    print(f"{path.name}: {solid.bounding_box()}, {solid.volume() / 1000:.2f} cm³")


if __name__ == "__main__":
    write_stl(faceplate(), OUTPUT / "checkerboard_carrier_220x170.stl")
    write_stl(g2_adapter(), OUTPUT / "g2_right_tip_adapter_cad_trial.stl")
    write_stl(g2_dual_jaw_bridge(), OUTPUT / G2_DUAL_BRIDGE_FILENAME)
