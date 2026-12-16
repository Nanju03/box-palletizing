"""MoveIt configuration for planning against the local RViz cell."""

from itertools import combinations
from pathlib import Path
from xml.etree import ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory
from launch_ros.parameter_descriptions import ParameterValue


def demo_description(source):
    model = ET.fromstring(source)
    for item in list(model):
        if item.tag in ("link", "joint") and item.get("name", "").startswith("sample_"):
            model.remove(item)
    return ET.tostring(model, encoding="unicode")


def planning_parameters(description):
    model = ET.fromstring(description)
    srdf = ET.Element("robot", name=model.get("name"))
    for arm, base in (("panda", "panda_link0"), ("nero", "nero_base_link")):
        group = ET.SubElement(srdf, "group", name=arm + "_arm")
        ET.SubElement(group, "chain", base_link=base, tip_link=arm + "_grasp_tcp")

    panda = Path.home() / "cobot_ws/src/moveit_resources/panda_moveit_config/config/panda.srdf"
    pairs = {
        tuple(sorted((item.get("link1"), item.get("link2"))))
        for item in ET.parse(panda).findall("disable_collisions")
    }
    for joint in model.findall("joint"):
        pairs.add(tuple(sorted((joint.find("parent").get("link"), joint.find("child").get("link")))))
    for group in (
        ("nero_link7", "nero_flange_link", "nero_g2_body"),
        ("nero_g2_body", "nero_g2_finger_1", "nero_g2_finger_2"),
    ):
        pairs.update(tuple(sorted(pair)) for pair in combinations(group, 2))
    for first, second in sorted(pairs):
        ET.SubElement(srdf, "disable_collisions", link1=first, link2=second, reason="Assembly")

    folder = Path(get_package_share_directory("moveit_configs_utils")) / "default_configs"
    ompl = yaml.safe_load((folder / "ompl_planning.yaml").read_text())
    ompl.update(yaml.safe_load((folder / "ompl_defaults.yaml").read_text()))
    for group in ("panda_arm", "nero_arm"):
        ompl[group] = {"planner_configs": ["RRTConnect"], "longest_valid_segment_fraction": 0.006}
    limits = {
        f"{arm}_joint{i}": {"has_acceleration_limits": True, "max_acceleration": 2.5}
        for arm in ("nero", "panda")
        for i in range(1, 8)
    }
    return {
        "robot_description": ParameterValue(description, value_type=str),
        "robot_description_semantic": ParameterValue(ET.tostring(srdf, encoding="unicode"), value_type=str),
        "robot_description_planning": {"joint_limits": limits},
        "planning_pipelines": ["ompl"],
        "default_planning_pipeline": "ompl",
        "ompl": ompl,
        "allow_trajectory_execution": False,
        "moveit_manage_controllers": False,
    }
