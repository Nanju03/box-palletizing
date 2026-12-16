"""Build the static RViz assembly with the centred checkerboard on both G2 jaws."""

import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET

import vtk

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent))
from build_cell import MM, box, link_geometry, mesh, mounted_link, vec


G2_DESCRIPTION = Path(
    "/home/operator/보관/development_environments/docker/ros2_ws/rosbackup/"
    "airbot-20260921-164232/workspaces/airbot_ws/src/airbot_description"
)
G2_MESHES = G2_DESCRIPTION / "meshes"
G2_MOUNT_YAW = math.radians(-45.0)
OPENING_PER_JAW = 0.010
JAW_ORIGIN_Z = 0.0635
JAW_FACE_X = 0.012
ADAPTER_DEPTH = 0.008
CARRIER_DEPTH = 0.006
PAPER_DEPTH = 0.0002
METAL = (0.69, 0.74, 0.79, 1)


def strip_stock_tip(path, destination):
    """Keep the archive CAD components behind the 12 mm bare carriage face."""
    reader = vtk.vtkSTLReader()
    reader.SetFileName(str(path))
    reader.Update()
    conn = vtk.vtkPolyDataConnectivityFilter()
    conn.SetInputConnection(reader.GetOutputPort())
    conn.SetExtractionModeToAllRegions()
    conn.Update()
    count = conn.GetNumberOfExtractedRegions()
    conn.SetExtractionModeToSpecifiedRegions()

    combined = vtk.vtkAppendPolyData()
    retained = 0
    for region in range(count):
        conn.InitializeSpecifiedRegionList()
        conn.AddSpecifiedRegion(region)
        conn.Update()
        component = vtk.vtkPolyData()
        component.DeepCopy(conn.GetOutput())
        unused = vtk.vtkCleanPolyData()
        unused.SetInputData(component)
        unused.Update()
        component = unused.GetOutput()
        if component.GetNumberOfCells() and component.GetBounds()[1] <= JAW_FACE_X + 1e-6:
            combined.AddInputData(component)
            retained += 1
    if not 0 < retained < count:
        raise ValueError(f"No separable distal tip in {path}")
    writer = vtk.vtkSTLWriter()
    writer.SetInputConnection(combined.GetOutputPort())
    writer.SetFileTypeToBinary()
    with TemporaryDirectory(dir=destination.parent) as staging:
        draft = Path(staging) / destination.name
        writer.SetFileName(str(draft))
        if writer.Write() != 1:
            raise OSError(f"Could not write bare jaw mesh: {destination}")
        if not destination.exists() or draft.read_bytes() != destination.read_bytes():
            draft.replace(destination)
    return destination


def replace_visuals(link, path):
    for tag in ("visual", "collision"):
        for child in link.findall(tag):
            link.remove(child)
    link_geometry(link, "visual", mesh(path), rgba=METAL)


def install_bare_jaws(robot):
    # Archived +Z is tool-forward. Match the previous rear housing plane relative to the NERO flange.
    body = robot.find("link[@name='nero_g2_body']")
    replace_visuals(body, G2_MESHES / "g2_base_link.STL")
    body_joint = robot.find("joint[@name='nero_g2_body_joint']/origin")
    body_joint.set("xyz", "0 0 0.013")
    body_joint.set("rpy", vec((0, 0, G2_MOUNT_YAW)))

    for index, side, direction in ((1, "left", -1), (2, "right", 1)):
        name = f"nero_g2_finger_{index}"
        source = G2_MESHES / f"g2_{side}_link.STL"
        replace_visuals(robot.find(f"link[@name='{name}']"),
                        strip_stock_tip(source, ROOT / f"g2_{side}_bare_jaw.stl"))
        # The archive joint opens each jaw along local +Z. Fix it at a single opening for display.
        slide = robot.find(f"joint[@name='{name}_joint']")
        slide.set("type", "fixed")
        for tag in ("axis", "limit", "mimic"):
            entry = slide.find(tag)
            if entry is not None:
                slide.remove(entry)
        origin = slide.find("origin")
        origin.set("xyz", vec((direction * OPENING_PER_JAW, 0, JAW_ORIGIN_Z)))
        origin.set("rpy", vec((0 if side == "left" else math.pi, -math.pi / 2, 0)))

    robot.remove(robot.find("link[@name='nero_grasp_tcp']"))
    robot.remove(robot.find("joint[@name='nero_grasp_tcp_joint']"))


def mount_checkerboard(robot):
    front = JAW_ORIGIN_Z + JAW_FACE_X + ADAPTER_DEPTH + CARRIER_DEPTH + PAPER_DEPTH
    target = "g2_checkerboard_target"
    # Both jaw faces support the bridge. TF has one parent at the G2 centreline.
    mounted_link(robot, target, "nero_g2_body", (0, 0, front))
    # The print STLs extend rearward in +Z, whereas the target frame +Z faces the camera.
    reverse = (math.pi, 0, 0)
    for name, file, depth, color in (
        ("g2_checkerboard_adapter", "g2_dual_jaw_bridge_54p44_cad_trial.stl",
         PAPER_DEPTH + CARRIER_DEPTH, (0.87, 0.52, 0.16, 1)),
        ("g2_checkerboard_carrier", "checkerboard_carrier_220x170.stl",
         PAPER_DEPTH, (0.20, 0.34, 0.43, 1)),
    ):
        link = mounted_link(robot, name, target, (0, 0, -depth), reverse)
        link_geometry(link, "visual", mesh(ROOT / file, MM), rgba=color)
    paper = mounted_link(robot, "g2_checkerboard_paper", target)
    link_geometry(paper, "visual", box(.220, .170, PAPER_DEPTH),
                  (0, 0, -PAPER_DEPTH / 2), rgba=(0.97, 0.97, 0.97, 1))
    ink = mounted_link(robot, "g2_checkerboard_ink", target)
    for row in range(6):
        for col in range(row % 2, 8, 2):
            link_geometry(ink, "visual", box(.025, .025, .00006),
                          ((col - 3.5) * .025, (2.5 - row) * .025, .00003),
                          rgba=(0.026, 0.029, 0.033, 1))


if __name__ == "__main__":
    tree = ET.parse(ROOT.parent / "photo_cell.urdf")
    tree.getroot().set("name", "g2_checkerboard_preview")
    install_bare_jaws(tree.getroot())
    mount_checkerboard(tree.getroot())
    ET.indent(tree, space="  ")
    tree.write(ROOT / "checkerboard_preview.urdf", encoding="utf-8", xml_declaration=True)
