#!/usr/bin/env bash
set -euo pipefail

control_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
robot_description=/tmp/panda_sim.urdf
robot_parameters=/tmp/panda_robot_state_publisher.yaml
python3 -B "$control_dir/panda_model.py" --output "$robot_description" --params "$robot_parameters"

ros2 run robot_state_publisher robot_state_publisher \
    --ros-args --params-file "$robot_parameters" > /tmp/panda_robot_state_publisher.log 2>&1 &
echo "$!" > /tmp/panda_robot_state_publisher.pid
ros2 run gazebo_ros spawn_entity.py -entity panda -file "$robot_description" -timeout 45
ros2 run controller_manager spawner \
    joint_state_broadcaster panda_arm_controller panda_hand_controller \
    --controller-manager-timeout 45 --activate-as-group
