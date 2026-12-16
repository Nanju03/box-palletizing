"""Humble Gazebo acceptance run for one B1, using the production USB bridge."""

import argparse
import math
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from gazebo_msgs.srv import DeleteEntity, GetEntityState
from geometry_msgs.msg import Point, Pose, Quaternion
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import (AttachedCollisionObject, BoundingVolume, CollisionObject, Constraints,
                             MoveItErrorCodes, OrientationConstraint, PlanningScene,
                             PositionConstraint, RobotState)
from moveit_msgs.srv import (ApplyPlanningScene, GetMotionPlan, GetStateValidity)
from parcel_interfaces.srv import MeasureBox, TurntableCommand
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

from grasp_model import ARM_JOINTS, CLOSED_GAP, JAWS


def coordinates(point):
    return np.array([point.x, point.y, point.z])


def point(xyz):
    return Point(**dict(zip('xyz', map(float, xyz))))


def quaternion(rotation):
    return Quaternion(**dict(zip('xyzw', rotation.as_quat().tolist())))


def collision(name, frame, primitive, dimensions, position):
    obj = CollisionObject(id=name, header=Header(frame_id=frame), operation=CollisionObject.ADD)
    obj.primitives = [SolidPrimitive(type=primitive, dimensions=list(dimensions))]
    obj.primitive_poses = [Pose(position=point(position), orientation=Quaternion(w=1.))]
    return obj


class Mission(Node):
    def __init__(self):
        super().__init__('one_b1_acceptance', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self)
        self.joints = None
        self.joint_time = 0.
        self.create_subscription(JointState, '/joint_states', self.feedback, qos_profile_sensor_data)
        self.plan = self.create_client(GetMotionPlan, '/plan_kinematic_path')
        self.execute = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')
        self.gripper = ActionClient(self, FollowJointTrajectory,
                                    '/g2_controller/follow_joint_trajectory')
        self.scene = self.create_client(ApplyPlanningScene, '/apply_planning_scene')
        self.valid = self.create_client(GetStateValidity, '/check_state_validity')
        self.box = self.create_client(MeasureBox, '/inspection/measure_b1')
        self.table = self.create_client(TurntableCommand, '/turntable/command')
        self.attach = self.create_client(DeleteEntity, '/palletizing/attach')
        self.release = self.create_client(DeleteEntity, '/palletizing/detach')
        self.entity = self.create_client(GetEntityState, '/gazebo/get_entity_state')
        self.session = ''
        self.number = 0

    def feedback(self, msg):
        if set(ARM_JOINTS + JAWS).issubset(msg.name):
            self.joints = msg
            self.joint_time = time.monotonic()

    def wait(self, future, timeout):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise TimeoutError('ROS operation timed out')
        return future.result()

    def call(self, client, req, timeout=10.):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError('Missing ' + client.srv_name)
        return self.wait(client.call_async(req), timeout)

    def action(self, client, goal, timeout):
        if not client.wait_for_server(timeout_sec=8.):
            raise RuntimeError('Action server unavailable')
        handle = self.wait(client.send_goal_async(goal), 5.)
        if not handle.accepted:
            raise RuntimeError('Action goal rejected')
        try:
            result = self.wait(handle.get_result_async(), timeout)
        except (TimeoutError, KeyboardInterrupt):
            self.wait(handle.cancel_goal_async(), 5.)
            raise
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f'Action ended with {result.status}: {result.result}')
        return result.result

    def pose(self, link):
        until = time.monotonic()+5.
        while time.monotonic() < until:
            rclpy.spin_once(self, timeout_sec=.04)
            try:
                tf = self.tf.lookup_transform('base_link', link, Time())
                if link == 'tcp_link':
                    age = (self.get_clock().now()-Time.from_msg(tf.header.stamp)).nanoseconds
                    if not -50_000_000 <= age <= 500_000_000:
                        continue
                return coordinates(tf.transform.translation)
            except TransformException:
                pass
        raise RuntimeError('Missing recent TF for ' + link)

    def apply(self, *, objects=(), attached=()):
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.world.collision_objects = list(objects)
        scene.robot_state.attached_collision_objects = list(attached)
        if not self.call(self.scene, ApplyPlanningScene.Request(scene=scene)).success:
            raise RuntimeError('Planning scene update failed')

    def arm_to(self, xyz, orientation, label):
        header = Header(frame_id='base_link')
        xyz_target = Pose(position=point(xyz), orientation=Quaternion(w=1.))
        constraint = Constraints(position_constraints=[PositionConstraint(
            header=header, link_name='tcp_link', weight=1.,
            constraint_region=BoundingVolume(primitives=[SolidPrimitive(
                type=SolidPrimitive.SPHERE, dimensions=[.0015])], primitive_poses=[xyz_target]))],
            orientation_constraints=[OrientationConstraint(
                header=header, link_name='tcp_link', orientation=orientation, weight=1.,
                absolute_x_axis_tolerance=.02, absolute_y_axis_tolerance=.02, absolute_z_axis_tolerance=.025)])
        req = GetMotionPlan.Request()
        m = req.motion_plan_request
        m.group_name, m.pipeline_id = 'arm', 'ompl'
        m.start_state.is_diff = True
        m.goal_constraints = [constraint]
        m.num_planning_attempts, m.allowed_planning_time = 6, 5.
        m.max_velocity_scaling_factor, m.max_acceleration_scaling_factor = .22, .20
        response = self.call(self.plan, req, 16.).motion_plan_response
        if response.error_code.val != MoveItErrorCodes.SUCCESS or not response.trajectory.joint_trajectory.points:
            raise RuntimeError(f'{label} planning failed: {response.error_code.val}')
        outcome = self.action(self.execute, ExecuteTrajectory.Goal(trajectory=response.trajectory), 55.)
        if outcome.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f'{label} execution failed: {outcome.error_code.val}')
        position = self.pose('tcp_link')
        if np.linalg.norm(position - xyz) > .005:
            raise RuntimeError(f'{label}: TCP feedback {position} missed {xyz}')
        print(label, 'TCP mm', np.round(position*1000, 1), flush=True)

    def jaws(self, gap):
        q = (gap-CLOSED_GAP)/2
        if not 0 <= q <= .035:
            raise ValueError(f'Requested gap {gap} exceeds the CAD stroke')
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(JAWS)
        goal.trajectory.points = [JointTrajectoryPoint(positions=[q,q], time_from_start=Duration(sec=1))]
        result = self.action(self.gripper, goal, 8.)
        if result.error_code != 0:
            raise RuntimeError(f'G2 controller error: {result.error_code}')
        rclpy.spin_once(self, timeout_sec=.1)
        if self.joints is None or time.monotonic()-self.joint_time > .5:
            raise RuntimeError('Missing G2 feedback')
        measured = sum(self.joints.position[self.joints.name.index(j)] for j in JAWS)+CLOSED_GAP
        if abs(measured - gap) > .0035:
            raise RuntimeError(f'G2 feedback gap {measured}, target {gap}')

    def object_position(self):
        req = GetEntityState.Request(name='b1', reference_frame='world')
        result = self.call(self.entity, req)
        if not result.success:
            raise RuntimeError('Gazebo B1 pose unavailable')
        return coordinates(result.state.pose.position)

    def guard_clear(self):
        sweep = collision('rotation_sweep', 'turntable_base', SolidPrimitive.CYLINDER,
                          [.22, .245], [0,0,.11])
        self.apply(objects=[sweep])
        rclpy.spin_once(self, timeout_sec=.08)
        js = self.joints
        if (js is None or time.monotonic()-self.joint_time > .5 or len(js.velocity)!=len(js.name)
                or any(abs(js.velocity[js.name.index(j)]) > .04 for j in ARM_JOINTS)):
            raise RuntimeError('Arm standstill not confirmed')
        req = GetStateValidity.Request(robot_state=RobotState(joint_state=js, is_diff=True))
        if not self.call(self.valid, req).valid:
            raise RuntimeError('NERO or its tool intersects the rotating zone')

    def board_motion(self, verb, placed=False):
        self.guard_clear()
        req = TurntableCommand.Request(command=verb, session=self.session, request_id=self.number,
                                       arm_clear=True, parcel_placed=placed)
        reply = self.call(self.table, req, 40.)
        if not reply.success:
            raise RuntimeError('Turntable '+verb+' failed: '+reply.message)
        self.number = reply.next_id
        self.apply(objects=[CollisionObject(id='rotation_sweep', operation=CollisionObject.REMOVE)])
        print('Bench',verb,reply.message,'station',reply.station,'index_seq',reply.index_seq,flush=True)
        return reply

    def run_demo(self, manual):
        self.pose('tcp_link')
        surface = self.pose('supply_surface')
        target = self.pose('station_input')
        scan = self.pose('station_scan')
        pivot = self.pose('turntable_base')
        handoff = self.pose('station_handoff')
        if manual:
            if input('검사대를 맞춰 고정하고 2번 홈 기준과 팔 퇴피를 확인한 후 READY 입력 > ').strip()!='READY':
                raise RuntimeError('Alignment not confirmed')
        self.apply(objects=[
            collision('worktop','base_link',SolidPrimitive.BOX,[1.35,1.05,.03],[.18,-.10,surface[2]-.0165]),
            collision('station_base','base_link',SolidPrimitive.CYLINDER,[.085,.12],pivot+[0,0,.0425]),
            collision('input_plate','base_link',SolidPrimitive.CYLINDER,[.014,.065],target-[0,0,.007]),
            collision('scan_plate','base_link',SolidPrimitive.CYLINDER,[.014,.065],scan-[0,0,.007]),
            collision('handoff_plate','base_link',SolidPrimitive.CYLINDER,[.014,.065],
                      handoff-[0,0,.007])])
        start = self.call(self.table, TurntableCommand.Request(command='STATUS'))
        if not start.success:
            raise RuntimeError('Turntable not ready: '+start.message)
        self.session, self.number = start.session, start.next_id
        self.board_motion('HOME')
        measurement = self.call(self.box, MeasureBox.Request())
        if not measurement.success:
            raise RuntimeError(measurement.message)
        top = coordinates(measurement.top.pose.position)
        size = coordinates(measurement.size)
        if measurement.top.header.frame_id != 'base_link':
            raise RuntimeError('Unexpected observation frame')
        print('YOLO B1',round(measurement.confidence,3),'xyz mm',np.round(top*1000,1),
              'size mm',np.round(size*1000,1), flush=True)
        rotation = measurement.top.pose.orientation
        long_axis = Rotation.from_quat([rotation.x,rotation.y,rotation.z,rotation.w]).as_matrix()[:,0]
        yaw = math.atan2(long_axis[1], long_axis[0]) % math.pi
        if yaw > math.pi/2:
            yaw -= math.pi
        down = quaternion(Rotation.from_euler('z', yaw+math.pi/2) * Rotation.from_euler('x', math.pi))
        z = np.array([0.,0.,1.])
        # Ten millimetres between the tip bottom and the support plane at pickup.
        pick = top - (size[2]-.010)*z
        place = target + .013*z
        self.jaws(size[1]+.018)
        self.arm_to(pick+.115*z, down, 'pick approach')
        self.arm_to(pick, down, 'pick')
        self.jaws(size[1])
        tool_req = DeleteEntity.Request(name='b1')
        attached = self.call(self.attach, tool_req)
        if not attached.success:
            raise RuntimeError(attached.status_message)
        held = collision('held_b1','tcp_link',SolidPrimitive.BOX,[size[1],size[0],size[2]],
                         [0,0,.010-size[2]/2])
        self.apply(attached=[AttachedCollisionObject(link_name='tcp_link', object=held,
                            touch_links=['nero_g2_finger_1','nero_g2_finger_2','tcp_link'])])
        self.arm_to(pick+.135*z, down, 'lift')
        if self.object_position()[2] < top[2]+.07:
            raise RuntimeError('B1 lift was not observed')
        self.arm_to(place+.105*z, down, 'place approach')
        self.arm_to(place, down, 'place')
        released = self.call(self.release, tool_req)
        if not released.success:
            raise RuntimeError(released.status_message)
        self.apply(attached=[AttachedCollisionObject(link_name='tcp_link',
                            object=CollisionObject(id='held_b1', operation=CollisionObject.REMOVE))])
        self.jaws(size[1]+.021)
        self.arm_to(place+.12*z, down, 'rise')
        self.arm_to(pick+.18*z, down, 'retreat')
        pos = self.object_position()
        if np.linalg.norm((pos-target)[:2])>.020 or abs(pos[2]-target[2]-size[2]/2)>.009:
            raise RuntimeError(f'B1 did not settle on input support: {pos}')
        done = self.board_motion('INDEX', placed=True)
        if (done.station,done.index_seq)!=(1,1):
            raise RuntimeError('Did not arrive at the first inspection index')
        pos = self.object_position()
        if np.linalg.norm((pos-scan)[:2])>.023 or abs(pos[2]-scan[2]-size[2]/2)>.009:
            raise RuntimeError(f'B1 did not arrive on scan support: {pos}')
        print('PASS one B1 at inspection station, position mm', np.round(pos*1000,1))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--manual-align', action='store_true', help='pause before HOME')
    args = parser.parse_args()
    rclpy.init()
    node = Mission()
    try:
        node.run_demo(args.manual_align)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
