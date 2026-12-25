"""The robot in the drawing: links with their masses, and joints. Both writers start from here."""
import shutil
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .errors import ModelError
from .joints import GROUND, find_joints
from .mesh import read_stl

BASE, TIP = 'base_link', 'tip'               # names of the drawing's frame and the tool tip
COLORS = {'blue': '0.25 0.52 0.90 1', 'orange': '1 0.55 0.20 1', 'green': '0.35 0.70 0.40 1',
          'pink': '0.80 0.35 0.55 1', 'violet': '0.55 0.45 0.80 1', 'grey': '0.62 0.64 0.67 1'}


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
    origins: dict = field(default_factory=dict)      # link -> origin of its frame, on its joint axis

    def color(self, link, part):
        """Name of a colour: the main part of a moving link has its own, everything else is grey."""
        *own, grey = COLORS
        if part != link or link == GROUND:
            return grey
        return own[next(k for k, j in enumerate(self.joints) if j.child == link) % len(own)]

    def copy_meshes(self, folder):
        """Copy the meshes next to a model file, so that its folder can be moved or sent."""
        (folder / 'meshes').mkdir(parents=True, exist_ok=True)
        for part in self.cad['components'].values():
            if part['mesh']:
                shutil.copyfile(self.folder / part['mesh'], folder / part['mesh'])

    def quantity(self, link, what):
        """One number of a link as the drawing has it: see docs/project_file.md."""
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
    taken = {GROUND, BASE, TIP} & {j.child for j in joints}
    if taken:
        raise ModelError(f'"{taken.pop()}" is a name that the model needs itself; give that part '
                         'another name in SolidWorks')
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
    robot.origins[GROUND] = np.zeros(3)
    for j in ordered:                        # on the joint axis, level with the part's own origin
        own = np.array(cad['components'][j.child]['origin'])
        on_axis = j.point + (own - j.point) @ j.axis * j.axis
        robot.origins[j.child] = on_axis if j.type == 'hinge' else own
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
