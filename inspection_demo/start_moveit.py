"""Start the Humble NERO MoveIt group for the Gazebo joint controllers."""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from grasp_model import ARM_JOINTS, JAWS, VENDOR
from prepare_sim import WORK


def configuration(description=None, semantic=None, use_sim_time=True):
    configs = VENDOR.parent / 'agx_arm_moveit/config'
    defaults = Path(get_package_share_directory('moveit_configs_utils')) / 'default_configs'
    ompl = yaml.safe_load((defaults / 'ompl_planning.yaml').read_text())
    ompl.update(yaml.safe_load((defaults / 'ompl_defaults.yaml').read_text()))
    ompl['arm'] = {'planner_configs': ['RRTConnect'], 'default_planner_config': 'RRTConnect',
                   'longest_valid_segment_fraction': .01}
    limits = yaml.safe_load((configs / 'joint_limits.yaml').read_text())
    limits['joint_limits'].pop('gripper', None)
    for name in JAWS:
        limits['joint_limits'][name] = {'has_acceleration_limits': True, 'max_acceleration': .25}
    return {
        'use_sim_time': use_sim_time,
        'robot_description': ParameterValue(description or (WORK / 'planning.urdf').read_text(), value_type=str),
        'robot_description_semantic': ParameterValue(semantic or (WORK / 'nero.srdf').read_text(), value_type=str),
        'robot_description_kinematics': yaml.safe_load((configs / 'kinematics.yaml').read_text()),
        'robot_description_planning': limits,
        'planning_pipelines': ['ompl'], 'default_planning_pipeline': 'ompl', 'ompl': ompl,
        'allow_trajectory_execution': True, 'moveit_manage_controllers': False,
        'moveit_controller_manager': 'moveit_simple_controller_manager/MoveItSimpleControllerManager',
        'moveit_simple_controller_manager': {'controller_names': ['arm_controller'],
            'arm_controller': {'action_ns': 'follow_joint_trajectory', 'type': 'FollowJointTrajectory',
                               'default': True, 'joints': list(ARM_JOINTS)}},
        'publish_planning_scene': True,
    }


if __name__ == '__main__':
    launch = LaunchService()
    launch.include_launch_description(LaunchDescription([Node(
        package='moveit_ros_move_group', executable='move_group',
        parameters=[configuration()], output='screen')]))
    raise SystemExit(launch.run())
