"""Start MoveIt move_group for the Panda already controlled by Gazebo."""

import argparse
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def moveit_parameters(urdf):
    defaults = Path(get_package_share_directory("moveit_configs_utils")) / "default_configs"
    ompl = yaml.safe_load((defaults / "ompl_planning.yaml").read_text())
    ompl.update(yaml.safe_load((defaults / "ompl_defaults.yaml").read_text()))
    ompl["panda_arm"] = {
        "planner_configs": ["RRTConnect"],
        "default_planner_config": "RRTConnect",
        "longest_valid_segment_fraction": 0.01,
    }
    joints = [f"panda_joint{i}" for i in range(1, 8)]
    return {
        "use_sim_time": True,
        "robot_description": ParameterValue(urdf.read_text(), value_type=str),
        "robot_description_semantic": ParameterValue(
            Path(__file__).with_name("panda.srdf").read_text(), value_type=str,
        ),
        "robot_description_kinematics": {
            "panda_arm": {
                "kinematics_solver": "kdl_kinematics_plugin/KDLKinematicsPlugin",
                "kinematics_solver_search_resolution": 0.005,
                "kinematics_solver_timeout": 0.10,
            },
        },
        "robot_description_planning": {
            "joint_limits": {
                joint: {"has_acceleration_limits": True, "max_acceleration": 2.5}
                for joint in joints
            },
        },
        "planning_pipelines": ["ompl"],
        "default_planning_pipeline": "ompl",
        "ompl": ompl,
        "allow_trajectory_execution": True,
        "moveit_manage_controllers": False,
        "moveit_controller_manager": "moveit_simple_controller_manager/MoveItSimpleControllerManager",
        "moveit_simple_controller_manager": {
            "controller_names": ["panda_arm_controller"],
            "panda_arm_controller": {
                "action_ns": "follow_joint_trajectory",
                "type": "FollowJointTrajectory",
                "default": True,
                "joints": joints,
            },
        },
        "trajectory_execution": {
            "allowed_execution_duration_scaling": 2.0,
            "allowed_goal_duration_margin": 2.0,
            "allowed_start_tolerance": 0.02,
        },
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
        "publish_robot_description_semantic": True,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("urdf", type=Path, help="the same generated URDF used in Gazebo")
    args = parser.parse_args()
    group = Node(package="moveit_ros_move_group", executable="move_group",
                 output="screen", parameters=[moveit_parameters(args.urdf)])
    service = LaunchService()
    service.include_launch_description(LaunchDescription([group]))
    return service.run()


if __name__ == "__main__":
    raise SystemExit(main())
