"""Preview NERO motion with a mounted G2 and receive-only SocketCAN feedback."""

import sys
import tempfile
import time
from pathlib import Path
from xml.etree import ElementTree as ET

import can
import rclpy
import yaml
from launch.actions import ExecuteProcess
from launch_ros.actions import Node as LaunchNode
from pyAgxArm.protocols.can_protocol.drivers.nero.default.parser import Parser
from pyAgxArm.utiles.fps import FPSManager
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState

from field_runtime import BASE, launch_all, model
from grasp_model import ARM_JOINTS, CLOSED_GAP, JAWS, TCP_Z, VENDOR
from start_moveit import configuration

JOINT_TOPIC = '/nero_wrist/joint_states'
JOINT_FRAMES = {0x2A5: 'joint_12', 0x2A6: 'joint_34', 0x2A7: 'joint_56', 0x2A9: 'joint_7'}


class WristPlanningState(Node):
    def __init__(self, bus, stroke):
        super().__init__('nero_wrist_planning_state')
        self.bus = bus
        self.stroke = stroke
        self.decoder = Parser(FPSManager())
        self.last_complete = time.monotonic()
        self.publisher = self.create_publisher(JointState, JOINT_TOPIC, 10)
        self.create_timer(.02, self.update_state)

    def update_state(self):
        for _ in range(64):
            frame = self.bus.recv(timeout=0)
            if frame is None:
                break
            if (not frame.is_remote_frame and not frame.is_error_frame and
                    not frame.is_extended_id and not frame.is_fd and len(frame.data) == 8):
                self.decoder.parse_packet(frame)
        segments = [getattr(self.decoder, name, None) for name in JOINT_FRAMES.values()]
        if all(segment is not None for segment in segments):
            oldest = min(segment.timestamp for segment in segments)
            newest = max(segment.timestamp for segment in segments)
            if 0 <= time.time() - oldest <= .25 and newest - oldest <= .1:
                arm = [getattr(segment.msg, f'joint_{index}')
                       for segment, indices in zip(segments, ((1, 2), (3, 4), (5, 6), (7,)))
                       for index in indices]
                msg = JointState(name=list(ARM_JOINTS + JAWS),
                                 position=[*arm, self.stroke / 2, self.stroke / 2])
                msg.header.stamp = Time(seconds=oldest).to_msg()
                self.publisher.publish(msg)
                self.last_complete = time.monotonic()
                return
        if time.monotonic() - self.last_complete > 2:
            raise RuntimeError('NERO 7축의 최신 CAN 상태를 받지 못했습니다.')


def run_feedback(interface, stroke):
    filters = [{'can_id': ident, 'can_mask': 0x7FF, 'extended': False} for ident in JOINT_FRAMES]
    with can.Bus(interface='socketcan', channel=interface, can_filters=filters,
                 ignore_config=True) as bus:
        rclpy.init(args=[])
        node = None
        try:
            node = WristPlanningState(bus, stroke)
            rclpy.spin(node)
        finally:
            if node is not None:
                node.destroy_node()
            rclpy.try_shutdown()


def launch_wrist_plan(cfg, interface, stroke, gui):
    cfg = dict(cfg)
    if cfg['tcp_z_mm'] is None:
        cfg['tcp_z_mm'] = TCP_Z * 1000
    if cfg['jaw_zero_gap_mm'] is None:
        cfg['jaw_zero_gap_mm'] = CLOSED_GAP * 1000
    with tempfile.TemporaryDirectory(prefix='nero-wrist-plan-') as tmp:
        stage = Path(tmp)
        robot, semantic = model(cfg, stage)
        params = configuration(ET.tostring(robot, encoding='unicode'), semantic, use_sim_time=False)
        # Humble RViz waits for the execution action during startup. MoveGroup
        # advertises it but rejects goals when trajectory execution is disabled.
        params['allow_trajectory_execution'] = False
        params['ompl']['start_state_max_bounds_error'] = .001
        description = {'robot_description': params['robot_description']}
        remap = [('joint_states', JOINT_TOPIC)]
        core = [
            ExecuteProcess(cmd=[sys.executable, __file__, interface, str(stroke)], output='screen'),
            LaunchNode(package='robot_state_publisher', executable='robot_state_publisher',
                       parameters=[description], remappings=remap, output='screen'),
            LaunchNode(package='moveit_ros_move_group', executable='move_group', parameters=[params],
                       remappings=remap, output='screen'),
        ]
        print(f'NERO {interface} 수신 · G2 모델 스트로크 {stroke * 1000:g} mm · MoveIt 계획 전용',
              flush=True)
        if gui:
            rviz = yaml.safe_load((VENDOR.parent / 'agx_arm_moveit/config/moveit.rviz').read_text())
            rviz['Visualization Manager']['Global Options']['Fixed Frame'] = BASE
            rviz_path = stage / 'wrist_plan.rviz'
            rviz_path.write_text(yaml.safe_dump(rviz))
            core.append(LaunchNode(package='rviz2', executable='rviz2', parameters=[params],
                                   arguments=['-d', str(rviz_path)], remappings=remap))
        return launch_all(core, core)


if __name__ == '__main__':
    try:
        run_feedback(sys.argv[1], float(sys.argv[2]))
    except (can.CanError, OSError, RuntimeError, ValueError) as error:
        sys.exit(str(error))
    except KeyboardInterrupt:
        sys.exit(130)
