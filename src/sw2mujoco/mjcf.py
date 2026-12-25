"""Write the robot as a MuJoCo model (MJCF)."""
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np

from .joints import GROUND
from .project import STEP
from .robot import BASE, COLORS, TIP


def numbers(a):
    return ' '.join(f'{x:.12g}' for x in np.ravel(a) + 0.0)


def write(robot, project, values, folder):
    """Write robot.xml and its meshes; values(expression) gives a MATLAB number."""
    robot.copy_meshes(folder)
    root = ET.Element('mujoco', model=project.assembly.stem)
    root.append(ET.Comment(' Written by sw2mujoco. Masses and inertias are the ones SolidWorks '
                           'reports. '))
    ET.SubElement(root, 'compiler', angle='radian', meshdir='meshes')
    option = ET.SubElement(root, 'option', timestep=f'{STEP:g}', integrator='RK4',
                           gravity=numbers([0, 0, -values(project.gravity)]))
    ET.SubElement(option, 'flag', energy='enable', contact='disable')
    visual = ET.SubElement(root, 'visual')
    ET.SubElement(visual, 'global', offwidth='1280', offheight='720')
    ET.SubElement(visual, 'headlight', ambient='.4 .4 .4', diffuse='.6 .6 .6', specular='0 0 0')
    asset = ET.SubElement(root, 'asset')
    ET.SubElement(asset, 'texture', type='skybox', builtin='gradient', rgb1='1 1 1',
                  rgb2='.85 .88 .92', width='256', height='256')
    for c in robot.cad['components'].values():
        if c['mesh']:
            ET.SubElement(asset, 'mesh', name=Path(c['mesh']).stem, file=Path(c['mesh']).name)

    # bodies keep the axes of the drawing; one frame turns the drawing's "up" to MuJoCo's +z
    quat = np.array([1.0, 0, 0, 0])
    if project.up[2] != 1:
        mujoco.mju_axisAngle2Quat(quat, np.cross(project.up, [0.0, 0, 1]), np.pi / 2)
    world = ET.SubElement(root, 'worldbody')
    ET.SubElement(world, 'light', directional='true', dir='.3 .6 -1', diffuse='.5 .5 .5')
    base = ET.SubElement(world, 'body', name=BASE, quat=numbers(quat))

    def fill(element, name):
        link, origin = robot.links[name], robot.origins[name]
        if name != GROUND:
            i = link.inertia
            ET.SubElement(element, 'inertial', pos=numbers(link.com - origin),
                          mass=numbers(link.mass),
                          fullinertia=numbers([i[0, 0], i[1, 1], i[2, 2], i[0, 1], i[0, 2], i[1, 2]]))
        for part in link.components:
            c = robot.cad['components'][part]
            if c['mesh']:
                q = np.zeros(4)
                mujoco.mju_mat2Quat(q, np.ravel(c['rotation']))
                ET.SubElement(element, 'geom', type='mesh', mesh=Path(c['mesh']).stem, name=part,
                              pos=numbers(np.array(c['origin']) - origin), quat=numbers(q),
                              rgba=COLORS[robot.color(name, part)])
        if robot.tip_link == name:
            ET.SubElement(element, 'site', name=TIP, pos=numbers(robot.tip - origin), size='.004')
        for setup, j in zip(project.joints, robot.joints):
            if j.parent == name:
                body = ET.SubElement(element, 'body', name=j.child,
                                     pos=numbers(robot.origins[j.child] - origin))
                joint = ET.SubElement(body, 'joint', name=setup.name, type=j.type,
                                      axis=numbers(j.axis), damping=numbers(values(setup.damping)),
                                      ref=numbers(values(setup.drawn_at)))
                if setup.limits:
                    joint.set('range', numbers(setup.limits))
                fill(body, j.child)

    fill(base, GROUND)
    if project.controller:
        motors = ET.SubElement(root, 'actuator')
        for setup in project.joints:         # ctrl is the torque in N m, or the force in N
            ET.SubElement(motors, 'motor', name=setup.name, joint=setup.name)
    ET.indent(root)
    path = folder / 'robot.xml'
    ET.ElementTree(root).write(path, encoding='utf-8')
    return path
