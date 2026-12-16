"""Import the mounted NERO tool geometry into the vendor MoveIt model."""

from pathlib import Path
from urllib.parse import unquote, urlsplit
from xml.etree import ElementTree as ET


CELL_MODEL_DIRECTORY = Path("/home/operator/development/projects/cobot_design/택배 적제/cell_model")
CHECKERBOARD_MODEL = CELL_MODEL_DIRECTORY / "g2_checkerboard/checkerboard_preview.urdf"
ALIGNMENT_CELL_MODEL = CELL_MODEL_DIRECTORY / "photo_cell.urdf"
G2_LINKS = (
    "nero_flange_link",
    "nero_g2_body",
    "nero_g2_finger_1",
    "nero_g2_finger_2",
)
TOOL_LINKS = (
    *G2_LINKS,
    "g2_checkerboard_target",
    "g2_checkerboard_adapter",
    "g2_checkerboard_carrier",
    "g2_checkerboard_paper",
    "g2_checkerboard_ink",
)


def apply_checkerboard_model(description, semantic):
    """Import only the fixed tool subtree and retain the validated collision envelope."""
    source = ET.parse(CHECKERBOARD_MODEL).getroot()
    robot = ET.fromstring(description)
    srdf = ET.fromstring(semantic)
    joints = {joint.find("child").get("link"): joint for joint in source.findall("joint")}

    for name in TOOL_LINKS:
        link = source.find(f"link[@name='{name}']")
        joint = joints.get(name)
        if link is None or joint is None:
            raise ValueError(f"Missing {name} in {CHECKERBOARD_MODEL}")

        parent = joint.find("parent")
        if joint.get("type") != "fixed" or parent.get("link") not in (*TOOL_LINKS, "nero_link7"):
            raise ValueError(f"Unexpected joint for {name} in {CHECKERBOARD_MODEL}")
        if robot.find(f"link[@name='{name}']") is not None or robot.find(
            f"joint[@name='{joint.get('name')}']"
        ) is not None:
            raise ValueError(f"The NERO model already defines the {name} tool link")

        if parent.get("link") == "nero_link7":
            parent.set("link", "link7")
        for collision in link.findall("collision"):
            link.remove(collision)
        for mesh in link.findall("visual/geometry/mesh"):
            uri = urlsplit(mesh.get("filename", ""))
            if uri.scheme == "file" and not Path(unquote(uri.path)).is_file():
                raise FileNotFoundError(f"Missing mesh for {name}: {unquote(uri.path)}")
        robot.extend((link, joint))

    # The two former attached-object boxes are now collision geometry on the
    # same rigid G2 link. RViz's visual display uses the CAD meshes above.
    body = robot.find("link[@name='nero_g2_body']")
    for size, center_z in (("0.138 0.057 0.085", "0.033"), ("0.220 0.170 0.0142", "0.0826")):
        collision = ET.SubElement(body, "collision")
        ET.SubElement(collision, "origin", xyz=f"0 0 {center_z}", rpy="0 0 0")
        ET.SubElement(ET.SubElement(collision, "geometry"), "box", size=size)
    ET.SubElement(
        srdf, "disable_collisions", link1="link7", link2="nero_g2_body", reason="Adjacent"
    )

    # The planning group's existing TCP now shares the CAD board front-center frame.
    tcp = robot.find("joint[@name='tcp_joint']")
    tcp.find("parent").set("link", "g2_checkerboard_target")
    tcp.find("origin").set("xyz", "0 0 0")
    tcp.find("origin").set("rpy", "0 0 0")
    return ET.tostring(robot, encoding="unicode"), ET.tostring(srdf, encoding="unicode")


def apply_alignment_model(description, semantic):
    """Use the cell's fixed G2 jaw holders with their removable tips absent."""
    source = ET.parse(ALIGNMENT_CELL_MODEL).getroot()
    robot = ET.fromstring(description)
    srdf = ET.fromstring(semantic)
    joints = {joint.find("child").get("link"): joint for joint in source.findall("joint")}

    for name in G2_LINKS:
        link = source.find(f"link[@name='{name}']")
        joint = joints[name]
        if robot.find(f"link[@name='{name}']") is not None or robot.find(
            f"joint[@name='{joint.get('name')}']"
        ) is not None:
            raise ValueError(f"The NERO model already defines the {name} tool link")
        parent = joint.find("parent")
        if parent.get("link") == "nero_link7":
            parent.set("link", "link7")
        if name in ("nero_g2_finger_1", "nero_g2_finger_2"):
            # The alignment uses the CAD zero-travel opening, with no G2 commands.
            joint.set("type", "fixed")
            for tag in ("axis", "limit", "mimic"):
                element = joint.find(tag)
                if element is not None:
                    joint.remove(element)
            for element in list(link):
                if element.get("name") in ("replacement_visual", "replacement_collision"):
                    link.remove(element)
        for mesh in link.iter("mesh"):
            uri = urlsplit(mesh.get("filename", ""))
            if uri.scheme == "file" and not Path(unquote(uri.path)).is_file():
                raise FileNotFoundError(f"Missing mesh for {name}: {unquote(uri.path)}")
        robot.extend((link, joint))

    # Ignore contacts only within the bolted flange and G2 mount assembly.
    for first, second in (
        ("link7", "nero_flange_link"),
        ("nero_flange_link", "nero_g2_body"),
        ("nero_g2_body", "nero_g2_finger_1"),
        ("nero_g2_body", "nero_g2_finger_2"),
    ):
        ET.SubElement(srdf, "disable_collisions", link1=first, link2=second, reason="Adjacent")

    tcp = robot.find("joint[@name='tcp_joint']")
    tcp.find("parent").set("link", "nero_g2_body")
    # Both nero_finger_*_mount.stl ends lie at jaw-local Z=36 mm. The
    # CAD jaw mounts put them at body X=73.6+36 mm, symmetric about Y=0
    # with their distal face centers averaging to body Z=0.
    tcp.find("origin").set("xyz", "0.1096 0 0")
    tcp.find("origin").set("rpy", joints["nero_grasp_tcp"].find("origin").get("rpy"))
    ET.SubElement(robot, "link", name="g2_alignment_tip")
    marker = ET.SubElement(robot, "joint", name="g2_alignment_tip_joint", type="fixed")
    ET.SubElement(marker, "parent", link="tcp_link")
    ET.SubElement(marker, "child", link="g2_alignment_tip")
    return ET.tostring(robot, encoding="unicode"), ET.tostring(srdf, encoding="unicode")
