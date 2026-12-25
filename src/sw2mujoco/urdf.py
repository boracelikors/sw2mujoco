"""Write the robot as a URDF, the robot description of ROS that many other programs read too."""
import xml.etree.ElementTree as ET

import numpy as np

from .joints import GROUND
from .mjcf import numbers
from .project import STEP
from .robot import BASE, COLORS, TIP

UNLIMITED = 1e6                              # URDF wants a number where there is no limit


def write(robot, project, values, folder, package=None, collision=False):
    """Write robot.urdf and its meshes; values(expression) gives a MATLAB number.

    The frame of a link lies on its joint axis and has the axes of the drawing in the drawn pose.
    With a ROS package name the meshes are package://name/meshes/..., otherwise relative paths.
    """
    robot.copy_meshes(folder)
    root = ET.Element('robot', name=project.assembly.stem)
    root.append(ET.Comment(' Written by sw2mujoco. Masses and inertias are the ones SolidWorks '
                           'reports. '))
    root.append(ET.Comment(' Only MuJoCo reads this element: the settings of the checked '
                           'simulation. '))
    only_mujoco = ET.SubElement(root, 'mujoco')
    ET.SubElement(only_mujoco, 'compiler', meshdir='meshes', strippath='true',
                  discardvisual='false', fusestatic='false')
    option = ET.SubElement(only_mujoco, 'option', timestep=f'{STEP:g}', integrator='RK4',
                           gravity=numbers([0, 0, -values(project.gravity)]))
    ET.SubElement(option, 'flag', energy='enable')

    def fixed(name, parent, child, xyz=(0, 0, 0), rpy=(0, 0, 0)):
        joint = ET.SubElement(root, 'joint', name=name, type='fixed')
        ET.SubElement(joint, 'parent', link=parent)
        ET.SubElement(joint, 'child', link=child)
        ET.SubElement(joint, 'origin', xyz=numbers(xyz), rpy=numbers(rpy))

    # one fixed joint turns the drawing's "up" to +z
    turn = {(1, 0, 0): (0, -np.pi / 2, 0), (0, 1, 0): (np.pi / 2, 0, 0), (0, 0, 1): (0, 0, 0)}
    ET.SubElement(root, 'link', name=GROUND)
    fixed('world_fixed', GROUND, BASE, rpy=turn[project.up])
    _link(root, robot, GROUND, package, collision)
    for setup, j in zip(project.joints, robot.joints):
        _link(root, robot, j.child, package, collision)
        kind = 'prismatic' if j.type == 'slide' else 'revolute' if setup.limits else 'continuous'
        joint = ET.SubElement(root, 'joint', name=setup.name, type=kind)
        ET.SubElement(joint, 'parent', link=BASE if j.parent == GROUND else j.parent)
        ET.SubElement(joint, 'child', link=j.child)
        # a URDF joint is 0 where its two frames coincide, so go back from the drawn pose to 0
        drawn = values(setup.drawn_at)
        xyz, back = robot.origins[j.child] - robot.origins[j.parent], np.eye(3)
        if j.type == 'slide':
            xyz = xyz - drawn * j.axis
        else:
            back = _rotation(j.axis, -drawn)
        ET.SubElement(joint, 'origin', xyz=numbers(xyz), rpy=numbers(_rpy(back)))
        ET.SubElement(joint, 'axis', xyz=numbers(j.axis))
        ET.SubElement(joint, 'dynamics', damping=numbers(values(setup.damping)), friction='0')
        if kind != 'continuous':
            low, high = setup.limits or (-UNLIMITED, UNLIMITED)
            ET.SubElement(joint, 'limit', lower=numbers(low), upper=numbers(high),
                          effort=numbers(UNLIMITED), velocity=numbers(UNLIMITED))
    if robot.tip is not None:
        parent = BASE if robot.tip_link == GROUND else robot.tip_link
        fixed('tip_fixed', parent, TIP, robot.tip - robot.origins[robot.tip_link])
        ET.SubElement(root, 'link', name=TIP)
    ET.indent(root)
    path = folder / 'robot.urdf'
    ET.ElementTree(root).write(path, encoding='utf-8', xml_declaration=True)
    return path


def _link(root, robot, name, package, collision):
    link, origin = robot.links[name], robot.origins[name]
    element = ET.SubElement(root, 'link', name=BASE if name == GROUND else name)
    if link.mass > 0:
        inertial = ET.SubElement(element, 'inertial')
        ET.SubElement(inertial, 'origin', xyz=numbers(link.com - origin), rpy='0 0 0')
        ET.SubElement(inertial, 'mass', value=numbers(link.mass))
        ET.SubElement(inertial, 'inertia', {
            f'i{"xyz"[a]}{"xyz"[b]}': numbers(link.inertia[a, b]) for a in range(3) for b in range(a, 3)})
    for part in link.components:
        c = robot.cad['components'][part]
        if not c['mesh']:
            continue
        for kind in ('visual', 'collision') if collision else ('visual',):
            shape = ET.SubElement(element, kind,
                                  name=part if kind == 'visual' else f'{part}_collision')
            ET.SubElement(shape, 'origin', xyz=numbers(np.array(c['origin']) - origin),
                          rpy=numbers(_rpy(np.array(c['rotation']))))
            ET.SubElement(ET.SubElement(shape, 'geometry'), 'mesh',
                          filename=(f'package://{package}/' if package else '') + c['mesh'])
            if kind == 'visual':
                color = robot.color(name, part)
                ET.SubElement(ET.SubElement(shape, 'material', name=color), 'color', rgba=COLORS[color])


def _rotation(axis, angle):
    """Rotation matrix about a unit vector."""
    x, y, z = axis
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * k @ k


def _rpy(r):
    """Roll, pitch and yaw of a rotation matrix: r = Rz(yaw) Ry(pitch) Rx(roll)."""
    flat = np.hypot(r[0, 0], r[1, 0])
    pitch = np.arctan2(-r[2, 0], flat)
    if flat < 1e-9:                          # pitch of 90 degrees: only yaw -+ roll is defined
        return np.arctan2(-r[1, 2], r[1, 1]), pitch, 0.0
    return np.arctan2(r[2, 1], r[2, 2]), pitch, np.arctan2(r[1, 0], r[0, 0])
