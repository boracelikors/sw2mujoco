"""Turn the drawing's links and joints into a MuJoCo model (MJCF)."""
import shutil
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import mujoco
import numpy as np

from .errors import ModelError
from .joints import GROUND, find_joints
from .mesh import read_stl
from .project import STEP

COLORS = ('.25 .52 .90 1', '1 .55 .20 1', '.35 .70 .40 1', '.80 .35 .55 1', '.55 .45 .80 1')


@dataclass
class Link:
    name: str
    components: list
    mass: float
    com: np.ndarray                          # drawn pose, assembly frame
    inertia: np.ndarray                      # about the com, assembly axes


@dataclass
class Robot:
    """The mechanism in the drawn pose. Joints are in the order of the project file."""
    cad: dict
    folder: Path                             # where the meshes are
    links: dict
    joints: list
    names: list                              # joint names from the project file
    tip: np.ndarray | None = None
    tip_link: str | None = None
    sizes: dict = field(default_factory=dict)

    def quantity(self, link, what):
        """One number of a link as the drawing has it: see the table in the README."""
        if link not in self.links or link == GROUND:
            raise ModelError(f'no link "{link}"; the drawing has '
                             f'{", ".join(n for n in self.links if n != GROUND)}')
        data = self.links[link]
        joint = next(j for j in self.joints if j.child == link)
        if what == 'mass':
            return data.mass
        if what.startswith('size_'):
            return float(self.sizes[link]['xyz'.index(what[-1])])
        if what == 'inertia':
            return float(joint.axis @ data.inertia @ joint.axis)
        if what == 'com':
            return _distance(data.com, joint)
        after = [j for j in self.joints if j.parent == link]
        if len(after) == 1:
            return _distance(after[0].point, joint)
        if not after and self.tip_link == link:
            return _distance(self.tip, joint)
        raise ModelError(f'"{link}.length" is not clear: the link needs exactly one next joint, '
                         'or the tip')


def _distance(point, joint):
    """Distance of a point from a joint axis."""
    offset = point - joint.point
    return float(np.linalg.norm(offset - offset @ joint.axis * joint.axis))


def build_robot(cad, folder, project):
    links, joints = find_joints(cad, project.pose_mates)
    for name, parts in links.items():
        if name != GROUND and sum(cad['components'][p]['mass'] for p in parts) <= 0:
            raise ModelError(f'the link made of {", ".join(parts)} has no mass; give its part a '
                             'material in SolidWorks')
    if sorted(j.child for j in joints) != sorted(s.link for s in project.joints):
        found = '\n'.join(f'  {j.type} between {j.parent} and {j.child}' for j in joints)
        raise ModelError('the [[joint]] entries do not match the drawing. The drawing has\n' + found)
    by_child = {j.child: j for j in joints}
    ordered = [by_child[s.link] for s in project.joints]
    for j, setup in zip(ordered, project.joints):
        if setup.axis == '-':
            j.axis = -j.axis
    robot = Robot(cad, Path(folder), {}, ordered, [s.name for s in project.joints])
    for name, components in links.items():
        robot.links[name] = _combine(name, components, cad)
        if name != GROUND:
            mesh = cad['components'][name]['mesh']
            points = read_stl(robot.folder / mesh).reshape(-1, 3) if mesh else np.zeros((1, 3))
            robot.sizes[name] = np.ptp(points, axis=0)
    if project.tip:
        if project.tip not in cad['components']:
            raise ModelError(f'tip component "{project.tip}" is not in the assembly')
        robot.tip = np.array(cad['components'][project.tip]['origin'])
        robot.tip_link = next(n for n, c in links.items() if project.tip in c)
    return robot


def _combine(name, components, cad):
    """Mass, centre of mass and inertia of several parts that move as one link."""
    parts = [cad['components'][c] for c in components]
    mass = sum(p['mass'] for p in parts)
    if mass <= 0:                            # only the ground may be like this
        return Link(name, components, 0.0, np.zeros(3), np.zeros((3, 3)))
    com = sum(p['mass'] * np.array(p['com']) for p in parts) / mass
    inertia = np.zeros((3, 3))
    for p in parts:
        d = np.array(p['com']) - com
        inertia += np.array(p['inertia']) + p['mass'] * (d @ d * np.eye(3) - np.outer(d, d))
    return Link(name, components, mass, com, inertia)


def _numbers(a):
    return ' '.join(f'{x:.12g}' for x in np.ravel(a) + 0.0)


def write_mjcf(robot, project, values, out_dir):
    """Write robot.xml and its meshes; values(expression) gives a MATLAB number."""
    out_dir = Path(out_dir)
    (out_dir / 'meshes').mkdir(parents=True, exist_ok=True)
    root = ET.Element('mujoco', model=project.assembly.stem)
    root.append(ET.Comment(' Written by sw2mujoco. Masses and inertias are the ones SolidWorks '
                           'reports. '))
    ET.SubElement(root, 'compiler', angle='radian', meshdir='meshes')
    option = ET.SubElement(root, 'option', timestep=f'{STEP:g}', integrator='RK4',
                           gravity=_numbers([0, 0, -values(project.gravity)]))
    ET.SubElement(option, 'flag', energy='enable', contact='disable')
    visual = ET.SubElement(root, 'visual')
    ET.SubElement(visual, 'global', offwidth='1280', offheight='720')
    ET.SubElement(visual, 'headlight', ambient='.4 .4 .4', diffuse='.6 .6 .6', specular='0 0 0')
    asset = ET.SubElement(root, 'asset')
    ET.SubElement(asset, 'texture', type='skybox', builtin='gradient', rgb1='1 1 1',
                  rgb2='.85 .88 .92', width='256', height='256')
    for c in robot.cad['components'].values():
        if c['mesh']:
            target = out_dir / c['mesh']
            if target.resolve() != (robot.folder / c['mesh']).resolve():
                shutil.copyfile(robot.folder / c['mesh'], target)
            ET.SubElement(asset, 'mesh', name=Path(c['mesh']).stem, file=Path(c['mesh']).name)

    # bodies keep the axes of the drawing; one frame turns the drawing's "up" to MuJoCo's +z
    up = np.array(project.up, float)
    quat = np.zeros(4)
    if up[2] == 1:
        quat[0] = 1
    else:
        turn = np.cross(up, [0, 0, 1])
        mujoco.mju_axisAngle2Quat(quat, turn, np.pi / 2)
    world = ET.SubElement(root, 'worldbody')
    ET.SubElement(world, 'light', directional='true', dir='.3 .6 -1', diffuse='.5 .5 .5')
    drawing = ET.SubElement(world, 'body', name='drawing', quat=_numbers(quat))

    def fill(element, name, origin, color):
        link = robot.links[name]
        if name != GROUND:
            i = link.inertia
            ET.SubElement(element, 'inertial', pos=_numbers(link.com - origin),
                          mass=_numbers(link.mass),
                          fullinertia=_numbers([i[0, 0], i[1, 1], i[2, 2], i[0, 1], i[0, 2], i[1, 2]]))
        for part in link.components:
            c = robot.cad['components'][part]
            if c['mesh']:
                q = np.zeros(4)
                mujoco.mju_mat2Quat(q, np.ravel(c['rotation']))
                ET.SubElement(element, 'geom', type='mesh', mesh=Path(c['mesh']).stem, name=part,
                              pos=_numbers(np.array(c['origin']) - origin), quat=_numbers(q),
                              rgba=color if part == name else '.62 .64 .67 1')
        if robot.tip_link == name:
            ET.SubElement(element, 'site', name='tip', pos=_numbers(robot.tip - origin), size='.004')
        for k, j in enumerate(robot.joints):
            if j.parent != name:
                continue
            setup = project.joints[k]
            # origin of the child body: on the joint axis, level with the child's own origin
            start = np.array(robot.cad['components'][j.child]['origin'])
            start = j.point + (start - j.point) @ j.axis * j.axis if j.type == 'hinge' else start
            body = ET.SubElement(element, 'body', name=j.child, pos=_numbers(start - origin))
            drawn = values(setup.drawn_at)
            ET.SubElement(body, 'joint', name=setup.name, type=j.type, axis=_numbers(j.axis),
                          damping=_numbers(values(setup.damping)), ref=_numbers(drawn))
            fill(body, j.child, start, COLORS[k % len(COLORS)])

    fill(drawing, GROUND, np.zeros(3), '.62 .64 .67 1')
    if project.controller:
        motors = ET.SubElement(root, 'actuator')
        for setup in project.joints:         # ctrl is the torque in N m, or the force in N
            ET.SubElement(motors, 'motor', name=setup.name, joint=setup.name)
    ET.indent(root)
    path = out_dir / 'robot.xml'
    ET.ElementTree(root).write(path, encoding='utf-8')
    return path


def load_mjcf(path, robot):
    """Compile the model; also returns the MuJoCo address of every joint, in project order."""
    try:
        model = mujoco.MjModel.from_xml_path(str(path))
    except ValueError as e:
        raise ModelError(f'MuJoCo does not accept the model: {e}') from None
    return model, np.array([model.joint(n).qposadr[0] for n in robot.names])
