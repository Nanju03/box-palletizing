"""Prepare NERO, table and RGB-D sensor inputs for the isolated Humble Gazebo run."""

import math
import shutil
from copy import deepcopy
from pathlib import Path
from urllib.parse import unquote, urlsplit
from xml.etree import ElementTree as ET

import numpy as np
import xacro
import yaml
from scipy.spatial.transform import Rotation
from grasp_model import ARM_JOINTS, CELL, JAWS, VENDOR, build_model

WORK = Path('/tmp/nero_inspection_sim')
AXIS = 'turntable_index_joint'


def element(parent, tag, text=None, **attrs):
    item = ET.SubElement(parent, tag, attrs)
    if text is not None:
        item.text = str(text)
    return item


def fixed(robot, name, parent, xyz, rpy='0 0 0'):
    link = element(robot, 'link', name=name)
    joint = element(robot, 'joint', name=name + '_mount', type='fixed')
    element(joint, 'origin', xyz=xyz, rpy=rpy)
    element(joint, 'parent', link=parent)
    element(joint, 'child', link=name)
    return link


def values(numbers):
    return ' '.join(f'{v:.9g}' for v in numbers)


def origin(link, chain):
    out = np.eye(4)
    while link in chain:
        joint = chain[link]
        o = joint.find('origin')
        if o is not None:
            transform = np.eye(4)
            transform[:3, 3] = np.fromstring(o.get('xyz', '0 0 0'), sep=' ')
            euler = np.fromstring(o.get('rpy', '0 0 0'), sep=' ')
            transform[:3, :3] = Rotation.from_euler('xyz', euler).as_matrix()
            out = transform @ out
        link = joint.find('parent').get('link')
    return out


def inertia(link, mass, radius):
    elt = element(link, 'inertial')
    element(elt, 'mass', value=str(mass))
    moment = str(0.4 * mass * radius**2)
    element(elt, 'inertia', ixx=moment, iyy=moment, izz=moment, ixy='0', ixz='0', iyz='0')


def shape(link, kind, attrs, xyz='0 0 0', *, visual=True, collision=True, color='0.5 0.5 0.5 1'):
    for tag, enabled in [('visual', visual), ('collision', collision)]:
        if enabled:
            item = element(link, tag)
            element(item, 'origin', xyz=xyz)
            element(element(item, 'geometry'), kind, **attrs)
            if tag == 'visual':
                element(element(item, 'material', name=link.get('name')+'_color'), 'color', rgba=color)


def local_meshes(root, staging=WORK):
    directory = staging / 'meshes'
    directory.mkdir(exist_ok=True)
    used = {}
    for mesh in root.iter('mesh'):
        source = Path(unquote(urlsplit(mesh.get('filename')).path))
        if source not in used:
            target = directory / (str(len(used)) + source.suffix.lower())
            shutil.copyfile(source, target)
            used[source] = target
        mesh.set('filename', used[source].as_uri())


def add_environment(robot):
    cad = ET.parse(CELL / 'photo_cell.urdf').getroot()
    chain = {j.find('child').get('link'): j for j in cad.findall('joint')}
    base = np.linalg.inv(origin('nero_base_link', chain))
    poses = {n: base @ origin(n, chain) for n in (
        'd435_supply_color_optical_frame', 'supply_board', 'turntable_base', 'tabletop')}
    supply = poses['supply_board'].copy()
    supply[:3, 3] += supply[:3, 2] * .00075
    fixed(robot, 'supply_surface', 'base_link', values(supply[:3, 3]))
    fixed(robot, 'd435_color_optical_frame', 'base_link',
          values(poses['d435_supply_color_optical_frame'][:3, 3]),
          values(Rotation.from_matrix(poses['d435_supply_color_optical_frame'][:3, :3]).as_euler('xyz')))
    fixed(robot, 'turntable_base', 'base_link', values(poses['turntable_base'][:3, 3]))
    for name in ('station_input', 'station_scan', 'station_handoff'):
        robot.extend((deepcopy(cad.find(f"link[@name='{name}']")), deepcopy(chain[name])))
    slots = [(np.linalg.inv(poses['turntable_base']) @ (base @ origin(name, chain)))[:3, 3]
             for name in ('station_input', 'station_scan', 'station_handoff')]
    return poses, supply, slots


def add_turntable(world, pivot, slots):
    """Standalone arbitrary-drive turntable. Gazebo contact carries the released box."""
    model = element(world, 'model', name='inspection_bench')
    element(model, 'pose', values(pivot) + ' 0 0 0')
    rotor = element(model, 'link', name='rotor')
    inert = element(rotor, 'inertial')
    element(inert, 'mass', '1.1')
    tensor = element(inert, 'inertia')
    for k, val in [('ixx', .018), ('iyy', .018), ('izz', .030)]:
        element(tensor, k, val)

    def part(name, primitive, size, position, color):
        for kind in ('visual', 'collision'):
            obj = element(rotor, kind, name=name+'_'+kind)
            element(obj,'pose', values(position))
            geom = element(element(obj,'geometry'), primitive)
            for k,val in size.items():
                element(geom,k,val)
            if kind == 'visual':
                material = element(obj, 'material')
                for k in ('ambient', 'diffuse'):
                    element(material, k, color)
            else:
                friction = element(element(element(obj,'surface'),'friction'),'ode')
                element(friction,'mu',1.2)
                element(friction,'mu2',1.2)

    part('hub','cylinder',{'radius':'.065','length':'.08'}, [0,0,.05,0,0,0], '.25 .28 .31 1')
    for i,(x,y,z) in enumerate(slots, 1):
        radius, yaw = math.hypot(x,y), math.atan2(y,x)
        part('arm'+str(i), 'box', {'size':values([radius,.032,.035])},
             [x/2,y/2,.076,0,0,yaw], '.36 .39 .42 1')
        part('plate'+str(i), 'cylinder', {'radius':'.065','length':'.018'},
             [x,y,z-.009,0,0,0], '.72 .60 .39 1')
    joint = element(model,'joint',name=AXIS,type='revolute')
    element(joint,'parent','world')
    element(joint,'child','rotor')
    axis = element(joint,'axis')
    element(axis,'xyz','0 0 1')
    element(element(axis,'dynamics'),'damping','.020')
    for filename,name,remap in [
            ('libgazebo_ros_force.so','drive','gazebo_ros_force:=torque'),
            ('libgazebo_ros_joint_state_publisher.so','feedback','joint_states:=joint_states')]:
        plugin = element(model,'plugin',filename=filename,name='turntable_'+name)
        ros = element(plugin,'ros')
        element(ros,'namespace','/sim_bench')
        element(ros,'remapping',remap)
        if name == 'drive':
            element(plugin,'link_name','rotor')
            element(plugin,'force_frame','world')
        else:
            element(plugin,'update_rate',60)
            element(plugin,'joint_name',AXIS)


def make_world(poses, supply, slots):
    sdf = ET.Element('sdf', version='1.6')
    w = element(sdf, 'world', name='one_b1')
    physics = element(w, 'physics', type='ode')
    element(physics, 'max_step_size', '.001')
    element(physics, 'real_time_update_rate', '1000')
    scene = element(w, 'scene')
    element(scene, 'ambient', '.7 .7 .7 1')
    element(scene, 'background', '.73 .73 .73 1')
    gui_camera = element(element(w, 'gui'), 'camera', name='cell_view')
    element(gui_camera, 'pose', '1.25 -1.25 1.15 0 0.60 2.30')
    light = element(w, 'light', name='worklight', type='directional')
    element(light, 'direction', '.2 .1 -1')
    element(light, 'diffuse', '.8 .8 .8 1')
    element(light, 'cast_shadows', 'true')
    def box(name, pos, size, color, static):
        model = element(w, 'model', name=name)
        element(model, 'pose', values(pos) + ' 0 0 0')
        element(model, 'static', 'true' if static else 'false')
        link = element(model, 'link', name='body')
        if not static:
            prop = element(link, 'inertial')
            element(prop, 'mass', '.07')
            inert = element(prop, 'inertia')
            for i, moment in zip(('ixx', 'iyy', 'izz'), (.000021, .000038, .000040)):
                element(inert, i, moment)
        for tag in ('visual', 'collision'):
            part = element(link, tag, name=tag)
            element(element(element(part, 'geometry'), 'box'), 'size', values(size))
            if tag == 'visual':
                material = element(part, 'material')
                for k in ('ambient', 'diffuse'):
                    element(material, k, color)
    table_z = poses['tabletop'][2, 3]
    box('worktop', [.18, -.10, table_z-.015], [1.35, 1.05, .030], '.46 .49 .50 1', True)
    box('board', poses['supply_board'][:3, 3], [.38, .50, .0015], '.70 .72 .72 1', True)
    box('b1', supply[:3, 3] + [.045, -.030, .0205], [.070, .045, .040], '.70 .48 .28 1', False)
    add_turntable(w, poses['turntable_base'][:3, 3], slots)
    camera = element(w, 'model', name='d435')
    element(camera, 'static', 'true')
    cam = poses['d435_supply_color_optical_frame']
    opt_to_gaz = np.array([[0., -1., 0.], [0., 0., -1.], [1., 0., 0.]])
    element(camera, 'pose', values([*cam[:3, 3], *Rotation.from_matrix(cam[:3, :3] @ opt_to_gaz).as_euler('xyz')]))
    sensor = element(element(camera, 'link', name='camera_link'), 'sensor', type='depth', name='d435')
    element(sensor, 'update_rate', '10')
    element(sensor, 'always_on', 'true')
    opt = element(sensor, 'camera')
    element(opt, 'horizontal_fov', '1.15')
    img = element(opt, 'image')
    for key, val in [('width', 640), ('height', 480), ('format', 'R8G8B8')]:
        element(img, key, val)
    clip = element(opt, 'clip')
    element(clip, 'near', '.08')
    element(clip, 'far', '2.5')
    plug = element(sensor, 'plugin', name='d435_rgbd', filename='libgazebo_ros_camera.so')
    ros = element(plug, 'ros')
    element(ros, 'namespace', '/nero_supply')
    for old, new in [('image_raw', 'color/image_raw'), ('depth/image_raw', 'aligned_depth_to_color/image_raw'),
                     ('camera_info', 'color/camera_info')]:
        element(ros, 'remapping', 'd435/' + old + ':=d435/' + new)
    element(plug, 'camera_name', 'd435')
    element(plug, 'frame_name', 'd435_color_optical_frame')
    state = element(w, 'plugin', name='gazebo_ros_state', filename='libgazebo_ros_state.so')
    element(element(state, 'ros'), 'namespace', '/gazebo')
    element(state, 'update_rate', 30)
    # A temporary fixed joint represents a successful parallel-jaw grasp in simulation.
    grasp = element(w, 'plugin', name='b1_grasp', filename='libpallet_grasp.so')
    for k, val in [('robot_model', 'nero'), ('tool_link', 'tcp_link'), ('parcel_link', 'body'),
                   ('max_distance', '.025'), ('kinematic_hold', 'false')]:
        element(grasp, k, val)
    ET.ElementTree(sdf).write(WORK / 'cell.world')


def grasp_semantics(robot):
    vendor_cfg = VENDOR.parent / 'agx_arm_moveit/config'
    srdf = ET.fromstring(xacro.process_file(str(vendor_cfg / 'agx_arm.srdf.xacro'),
          mappings={'arm_type':'nero', 'effector_type':'none', 'revo2_type':'left'}).toxml())
    srdf.set('name', robot.get('name'))
    for a, b in [('link7', 'nero_flange_link'), ('nero_flange_link', 'nero_g2_body'),
                 ('nero_g2_body','nero_g2_finger_1'), ('nero_g2_body','nero_g2_finger_2')]:
        element(srdf, 'disable_collisions', link1=a, link2=b, reason='Adjacent')
    return ET.tostring(srdf, encoding='unicode')


def write_description():
    WORK.mkdir(exist_ok=True)
    robot = build_model()
    for name in ('nero_flange_link', 'nero_g2_body', 'nero_g2_finger_1', 'nero_g2_finger_2', 'tcp_link'):
        link = robot.find(f"link[@name='{name}']")
        if link.find('inertial') is None:
            inertia(link, .20 if name == 'nero_g2_body' else .04, .03)
    (WORK / 'nero.srdf').write_text(grasp_semantics(robot))
    # Use portable mesh paths in both the planner and simulator.
    poses, surface, slots = add_environment(robot)
    local_meshes(robot)
    (WORK / 'planning.urdf').write_text(ET.tostring(robot, encoding='unicode'))
    controllers = {'arm_controller': list(ARM_JOINTS), 'g2_controller': list(JAWS)}
    conf = {'use_sim_time': True, 'update_rate': 500,
            'joint_state_broadcaster': {'type': 'joint_state_broadcaster/JointStateBroadcaster'}}
    config = {'controller_manager': {'ros__parameters': conf}}
    for ctrl, joints in controllers.items():
        conf[ctrl] = {'type': 'joint_trajectory_controller/JointTrajectoryController'}
        config[ctrl] = {'ros__parameters': {'joints': joints, 'command_interfaces': ['position'],
                                             'state_interfaces': ['position', 'velocity'],
                                             'state_publish_rate': 50.0}}
    (WORK / 'controllers.yaml').write_text(yaml.safe_dump(config))
    control = element(robot, 'ros2_control', name='InspectionGazebo', type='system')
    element(element(control,'hardware'), 'plugin','gazebo_ros2_control/GazeboSystem')
    initial = dict(zip(ARM_JOINTS, (.08,.25,-.10,0,0,0,0)))
    initial.update({j: .025 for j in JAWS})
    for name, value in initial.items():
        joint = element(control, 'joint', name=name)
        element(joint, 'command_interface', name='position')
        position = element(joint, 'state_interface', name='position')
        element(position, 'param', str(value), name='initial_value')
        element(joint, 'state_interface', name='velocity')
    for joint in ('tcp_joint',):
        element(element(robot, 'gazebo', reference=joint), 'preserveFixedJoint', 'true')
    for link in robot.findall('link'):
        ext = element(robot, 'gazebo', reference=link.get('name'))
        element(ext, 'gravity', 'false')
        if link.get('name').startswith('inspection_slot_'):
            element(ext, 'mu1', '1.2')
            element(ext, 'mu2', '1.2')
    plug = element(element(robot, 'gazebo'), 'plugin', name='nero_control', filename='libgazebo_ros2_control.so')
    element(plug, 'parameters', str(WORK / 'controllers.yaml'))
    xml = ET.tostring(robot, encoding='unicode')
    (WORK / 'simulation.urdf').write_text(xml)
    (WORK / 'publisher.yaml').write_text(yaml.safe_dump({'robot_state_publisher': {
            'ros__parameters': {'use_sim_time': True, 'robot_description': xml}}}))
    make_world(poses, surface, slots)


if __name__ == '__main__':
    write_description()
