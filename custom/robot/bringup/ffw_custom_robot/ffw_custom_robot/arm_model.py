"""
Build the arm collision model used by teleoperation on the mixed robot.

ROBOTIS ships one Cyclo model for SG2 (two grippers) and one for SH5 (two hands).
The left side here comes from the SG2 model and the right side from the SH5 model,
so self-collision checks see the fitted end effectors and each arm carries the joint
limits of its official model.
"""

import os
import re
import tempfile
import xml.etree.ElementTree as ET

WRIST_LINK = 'arm_r_link7'
RIGHT_ARM_JOINT = re.compile(r'arm_r_joint[1-7]')


def _subtree(robot, root_link):
    """Return the joints and links that hang below root_link."""
    links = {link.get('name'): link for link in robot.findall('link')}
    pending, joints, children = [root_link], [], []
    while pending:
        parent = pending.pop(0)
        for joint in robot.findall('joint'):
            if joint.find('parent').get('link') == parent:
                child = joint.find('child').get('link')
                joints.append(joint)
                children.append(links[child])
                pending.append(child)
    if not joints:
        raise ValueError(f'Nothing is attached below {root_link}')
    return joints, children


def merge_urdf(sg2, sh5):
    """
    Put the SH5 right arm limits and hand on the SG2 model.

    Returns the merged robot element, the removed link names and the added link names.
    """
    sh5_joints = {joint.get('name'): joint for joint in sh5.findall('joint')}
    for index, element in enumerate(list(sg2)):
        if element.tag == 'joint' and RIGHT_ARM_JOINT.fullmatch(element.get('name')):
            sg2[index] = sh5_joints[element.get('name')]

    old_joints, old_links = _subtree(sg2, WRIST_LINK)
    new_joints, new_links = _subtree(sh5, WRIST_LINK)
    for element in old_joints + old_links:
        sg2.remove(element)
    sg2.extend(new_links + new_joints)
    return (
        sg2,
        {link.get('name') for link in old_links},
        {link.get('name') for link in new_links},
    )


def merge_srdf(sg2, sh5, removed_links, added_links, merged_links):
    """Swap the right end effector entries in the disabled collision pairs."""
    def pair(element):
        return element.get('link1'), element.get('link2')

    for element in sg2.findall('disable_collisions'):
        if removed_links.intersection(pair(element)):
            sg2.remove(element)
    for element in sh5.findall('disable_collisions'):
        if added_links.intersection(pair(element)) and set(pair(element)) <= merged_links:
            sg2.append(element)
    return sg2


def write_mixed_model(models_dir, output_dir=None):
    """Write the merged URDF and SRDF files and return their teleoperation parameters."""
    output_dir = output_dir or tempfile.mkdtemp(prefix='ffw_sg2l_sh5r_model_')

    def load(name):
        return ET.parse(os.path.join(models_dir, name)).getroot()

    def save(robot, name):
        path = os.path.join(output_dir, name)
        ET.ElementTree(robot).write(path, encoding='utf-8', xml_declaration=True)
        return path

    urdf, removed, added = merge_urdf(load('ffw_sg2_follower.urdf'),
                                      load('ffw_sh5_follower.urdf'))
    merged_links = {link.get('name') for link in urdf.findall('link')}
    parameters = {'follower_urdf_path': save(urdf, 'ffw_sg2l_sh5r_follower.urdf')}
    for key, variant in (('follower_srdf_path', 'modified'),
                         ('model_action_follower_srdf_path', 'default')):
        srdf = merge_srdf(load(f'ffw_sg2_follower_{variant}.srdf'),
                          load(f'ffw_sh5_follower_{variant}.srdf'),
                          removed, added, merged_links)
        parameters[key] = save(srdf, f'ffw_sg2l_sh5r_follower_{variant}.srdf')
    return parameters
