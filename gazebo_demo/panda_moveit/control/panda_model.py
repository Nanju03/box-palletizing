"""Add Gazebo Classic control and inertias to the local MoveIt Panda description."""

import argparse
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


HERE = Path(__file__).resolve().parent
JOINTS = {f"panda_joint{index}": value for index, value in enumerate(
    (0.0, -0.785398, 0.0, -2.356194, 0.0, 1.570796, 0.785398), 1
)}
FINGERS = {"panda_finger_joint1": 0.003, "panda_finger_joint2": 0.003}
MESH_PREFIX = "package://moveit_resources_panda_description/"


def child(parent, tag, text=None, **attributes):
    element = ET.SubElement(parent, tag, attributes)
    element.text = text
    return element


def inertial(link, data):
    params = child(link, "inertial")
    child(params, "origin", **data["origin"])
    child(params, "mass", value=str(data["mass"]))
    child(params, "inertia", **{f"i{k}": str(v) for k, v in data["inertia"].items()})


def build(description, controllers):
    robot = ET.parse(description / "urdf/panda.urdf").getroot()
    for mesh in robot.iter("mesh"):
        original = mesh.attrib["filename"]
        if not original.startswith(MESH_PREFIX):
            raise ValueError(f"Unexpected Panda mesh path: {original}")
        source = description / original.removeprefix(MESH_PREFIX)
        if not source.is_file():
            raise FileNotFoundError(source)
        mesh.set("filename", source.resolve().as_uri())

    with (HERE / "panda_inertial.yaml").open() as stream:
        inertias = yaml.safe_load(stream)
    for link in robot.findall("link"):
        name = link.attrib["name"].removeprefix("panda_")
        if name != "link8":
            visual_mesh = link.find("visual/geometry/mesh")
            collision_mesh = link.find("collision/geometry/mesh")
            if visual_mesh is not None and collision_mesh is not None:
                # Gazebo Classic's local renderer draws the Panda STL meshes.
                # The visual Collada assets for this description are invisible.
                visual_mesh.set("filename", collision_mesh.attrib["filename"].removeprefix("file://"))
            inertial(link, inertias[name])
            # Ideal arm gravity compensation in the demo controller. Parcel
            # gravity remains active, including when the tool carries a load.
            extension = child(robot, "gazebo", reference=link.attrib["name"])
            child(extension, "gravity", "false")
            color = "White" if name in {"link1", "link2", "link3", "link4", "link5"} else "Grey"
            child(extension, "material", f"Gazebo/{color}")

    child(robot, "link", name="world")
    mount = child(robot, "joint", name="panda_world_joint", type="fixed")
    child(mount, "parent", link="world")
    child(mount, "child", link="panda_link0")
    child(mount, "origin", rpy="0 0 0", xyz="0 0 0")
    # A slim placeholder for the custom top-contact tool. The wrist and hand
    # frames share their origins and Z axes. The tip is at local Z = 0.145 m.
    # Gazebo reduces these inertial-free/fixed flange joints into link7; TF
    # and MoveIt still expose the original link8 and hand frames.
    hand = robot.find("link[@name='panda_hand']")
    for tag in ("visual", "collision"):
        extension = child(hand, tag, name="suction_placeholder")
        child(extension, "origin", rpy="0 0 0", xyz="0 0 0.085")
        child(child(extension, "geometry"), "cylinder", radius="0.009", length="0.120")
        if tag == "visual":
            material = child(extension, "material", name="suction_orange")
            child(material, "color", rgba="0.98 0.51 0.10 1")

    # Back up both finger axes with simulated position commands. Explicitly
    # command each axis rather than keeping the source URDF's mimic relation.
    finger = robot.find("joint[@name='panda_finger_joint2']")
    finger.remove(finger.find("mimic"))
    for name in FINGERS:
        link = "panda_leftfinger" if name.endswith("1") else "panda_rightfinger"
        extension = child(robot, "gazebo", reference=link)
        child(extension, "mu1", "1.1")
        child(extension, "mu2", "1.1")

    control = child(robot, "ros2_control", name="PandaGazeboSystem", type="system")
    child(child(control, "hardware"), "plugin", "gazebo_ros2_control/GazeboSystem")
    for name, initial in (JOINTS | FINGERS).items():
        joint = child(control, "joint", name=name)
        child(joint, "command_interface", name="position")
        position = child(joint, "state_interface", name="position")
        child(position, "param", str(initial), name="initial_value")
        child(joint, "state_interface", name="velocity")

    gz_plugin = child(child(robot, "gazebo"), "plugin",
                      name="gazebo_ros2_control", filename="libgazebo_ros2_control.so")
    child(gz_plugin, "robot_param", "robot_description")
    child(gz_plugin, "robot_param_node", "robot_state_publisher")
    child(gz_plugin, "parameters", str(controllers.resolve()))
    return ET.ElementTree(robot)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--description", type=Path, default=Path("/panda_description"))
    parser.add_argument("--controllers", type=Path, default=HERE / "controllers.yaml")
    parser.add_argument("--output", type=Path, default=Path("/tmp/panda_sim.urdf"))
    parser.add_argument("--params", type=Path, help="write a robot_state_publisher parameters file")
    args = parser.parse_args()
    document = build(args.description, args.controllers)
    ET.indent(document)
    # Humble's spawn_entity.py parses the file as a Unicode string.
    document.write(args.output, encoding="utf-8", xml_declaration=False)
    if args.params is not None:
        robot_params = {"robot_description": args.output.read_text(), "use_sim_time": True}
        with args.params.open("w") as stream:
            yaml.safe_dump({"robot_state_publisher": {"ros__parameters": robot_params}}, stream)


if __name__ == "__main__":
    main()
