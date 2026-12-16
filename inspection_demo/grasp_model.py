"""Build the NERO picking model with the two G2_Gripper STEP instances."""

import argparse
import math
from copy import deepcopy
from pathlib import Path
from urllib.parse import unquote, urlsplit
from xml.etree import ElementTree as ET

CELL = Path('/home/operator/development/projects/cobot_design/택배 적제/cell_model')
VENDOR = Path('/home/operator/environments/ros/ros2_jazzy_ws/src/agx_arm_ros/src/agx_arm_description')
TIP = Path(__file__).with_name('g2_pick_tip.stl')
ARM_JOINTS = tuple(f'joint{i}' for i in range(1, 8))
JAWS = ('nero_g2_finger_1_joint', 'nero_g2_finger_2_joint')
# CAD mounting-hole datum and furthest tooth in the 40 mm working band, metres.
JAW_DATUM = 0.01722
TOOTH_X = 0.004
CLOSED_GAP = 2 * (JAW_DATUM - TOOTH_X)
JAW_ORIGIN_Z = 0.0635
# In the mounted G2 meshes jaw-local +X is body +Z; the bare faces end at X=12 mm.
BARE_TCP_Z = JAW_ORIGIN_Z + 0.012
TCP_Z = BARE_TCP_Z + 0.065


def build_model(tcp_z=TCP_Z, closed_gap=CLOSED_GAP, jaw_travel=.035, *, pickup_tips=True):
    """Use the bare jaw face midpoint as the TCP when the removable tips are absent."""
    arm = ET.parse(VENDOR / 'agx_arm_urdf/nero/urdf/nero_description.urdf').getroot()
    mounted = ET.parse(CELL / 'g2_checkerboard/checkerboard_preview.urdf').getroot()
    for name in ('nero_flange_link', 'nero_g2_body', 'nero_g2_finger_1', 'nero_g2_finger_2'):
        link = mounted.find(f"link[@name='{name}']")
        joint = next(j for j in mounted.findall('joint') if j.find('child').get('link') == name)
        if joint.find('parent').get('link') == 'nero_link7':
            joint.find('parent').set('link', 'link7')
        if link.find('collision') is None:
            collision = deepcopy(link.find('visual'))
            collision.tag = 'collision'
            if collision.find('material') is not None:
                collision.remove(collision.find('material'))
            link.append(collision)
        if joint.get('name') in JAWS:
            # Both local +Z axes open the two jaws symmetrically in the vendor model.
            joint.set('type', 'prismatic')
            joint.find('origin').set('xyz', f'0 0 {JAW_ORIGIN_Z}')
            ET.SubElement(joint, 'axis', xyz='0 0 1')
            ET.SubElement(joint, 'limit', lower='0', upper=str(jaw_travel), velocity='0.04', effort='6')
            if pickup_tips:
                tip_z = .012 + tcp_z - TCP_Z
                jaw_offset = JAW_DATUM + (closed_gap - CLOSED_GAP) / 2
                for tag in ('visual', 'collision'):
                    tip = ET.SubElement(link, tag, name='pickup_tip_' + tag)
                    ET.SubElement(tip, 'origin', xyz=f'{tip_z:.8f} 0 {jaw_offset:.8f}',
                                  rpy=f'0 {math.pi / 2} 0')
                    ET.SubElement(ET.SubElement(tip, 'geometry'), 'mesh',
                                  filename=TIP.as_uri(), scale='0.001 0.001 0.001')
                    if tag == 'visual':
                        material = ET.SubElement(tip, 'material', name='pickup_tip')
                        ET.SubElement(material, 'color', rgba='0.17 0.43 0.47 1')
        arm.extend((link, joint))
    ET.SubElement(arm, 'link', name='tcp_link')
    joint = ET.SubElement(arm, 'joint', name='tcp_joint', type='fixed')
    ET.SubElement(joint, 'parent', link='nero_g2_body')
    ET.SubElement(joint, 'child', link='tcp_link')
    tool_z = tcp_z if pickup_tips else BARE_TCP_Z
    ET.SubElement(joint, 'origin', xyz=f'0 0 {tool_z:.8f}', rpy='0 0 0')
    for mesh in arm.iter('mesh'):
        uri = urlsplit(mesh.get('filename'))
        if uri.scheme == 'package' and uri.netloc == 'agx_arm_description':
            path = VENDOR / uri.path.lstrip('/')
        elif uri.scheme == 'file':
            path = Path(unquote(uri.path))
        else:
            raise ValueError('Unknown mesh URI: ' + mesh.get('filename'))
        if not path.is_file():
            raise FileNotFoundError(path)
        mesh.set('filename', path.resolve().as_uri())
    return arm


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    model = ET.ElementTree(build_model())
    ET.indent(model)
    model.write(args.output, encoding='utf-8', xml_declaration=True)
