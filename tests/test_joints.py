"""Joints from mates, with small hand-made assemblies."""
import numpy as np
import pytest

from sw2mujoco.errors import ModelError
from sw2mujoco.joints import find_joints

X, Y, Z = (1, 0, 0), (0, 1, 0), (0, 0, 1)


def part(mass=1.0, fixed=False):
    return dict(fixed=fixed, mass=mass)


def entity(component, kind, point=(0, 0, 0), direction=Z):
    return dict(component=component, kind=kind, point=list(point), direction=list(direction))


def mate(name, type, *entities, limits=False):
    return dict(name=name, type=type, entities=list(entities), limits=limits)


def assembly(mates, **parts):
    return dict(components={'base': part(fixed=True), **{k: part(v) for k, v in parts.items()}},
                mates=mates)


def hinge(a, b, point, axis=Z, tag=''):
    return [mate(f'pin{tag}', 'concentric', entity(a, 'cylinder', point, axis),
                 entity(b, 'cylinder', point, axis)),
            mate(f'face{tag}', 'coincident', entity(a, 'plane', point, axis),
                 entity(b, 'plane', point, axis))]


def test_hinge_axis_and_point():
    tilted = np.array([1, 2, -3]) / np.sqrt(14)
    cad = assembly(hinge('base', 'arm', (.1, .2, .3), tilted), arm=1)
    links, (joint,) = find_joints(cad)
    assert (joint.type, joint.parent, joint.child) == ('hinge', 'world', 'arm')
    np.testing.assert_allclose(joint.axis, -tilted, atol=1e-9)       # dominant component positive
    np.testing.assert_allclose(np.cross(joint.point - [.1, .2, .3], tilted), 0, atol=1e-9)
    assert links == {'world': ['base'], 'arm': ['arm']}


def test_slider_from_two_planes():
    cad = assembly([mate('top', 'coincident', entity('base', 'plane', direction=Y),
                         entity('cart', 'plane', direction=Y)),
                    mate('side', 'distance', entity('base', 'plane', direction=Z),
                         entity('cart', 'plane', (0, 0, .1), Z))], cart=1)
    _, (joint,) = find_joints(cad)
    assert joint.type == 'slide'
    np.testing.assert_allclose(joint.axis, X, atol=1e-9)


def test_parts_mated_solid_are_one_link_named_after_the_heaviest():
    cad = assembly([*hinge('base', 'pin', (0, 0, 0)),
                    mate('glue', 'lock', entity('pin', 'plane'), entity('arm', 'plane'))],
                   pin=.1, arm=2)
    links, (joint,) = find_joints(cad)
    assert joint.child == 'arm' and sorted(links['arm']) == ['arm', 'pin']


def test_second_link_held_in_plane_by_the_base():
    """The usual shortcut: both links lie on the base plane, the elbow is only concentric."""
    cad = assembly([*hinge('base', 'one', (0, 0, 0)),
                    mate('elbow', 'concentric', entity('one', 'cylinder', X), entity('two', 'cylinder', X)),
                    mate('flat', 'coincident', entity('base', 'plane'), entity('two', 'plane', X))],
                   one=1, two=1)
    _, joints = find_joints(cad)
    assert [(j.parent, j.child, j.type) for j in joints] == [('world', 'one', 'hinge'),
                                                             ('one', 'two', 'hinge')]
    np.testing.assert_allclose(joints[1].point, X, atol=1e-9)


def test_limit_mate_does_not_lock_the_joint():
    cad = assembly([*hinge('base', 'arm', (0, 0, 0)),
                    mate('stop', 'angle', entity('base', 'plane', direction=X),
                         entity('arm', 'plane', direction=X), limits=True)], arm=1)
    assert len(find_joints(cad)[1]) == 1


def test_pose_mate_must_be_named():
    pose = mate('start', 'parallel', entity('base', 'plane', direction=X),
                entity('arm', 'plane', direction=X))
    cad = assembly([*hinge('base', 'arm', (0, 0, 0)), pose], arm=1)
    with pytest.raises(ModelError, match='no part can move.*start'):
        find_joints(cad)
    assert len(find_joints(cad, ['start'])[1]) == 1
    with pytest.raises(ModelError, match='not found'):
        find_joints(cad, ['strat'])


def test_loose_part_is_refused():
    cad = assembly(hinge('base', 'arm', (0, 0, 0))[:1], arm=1)      # turns and slides
    with pytest.raises(ModelError, match='arm: not attached'):
        find_joints(cad)


def test_closed_loop_is_refused():
    corners = [(0, 0, 0), (0, 1, 0), (2, 1, 0), (2, 0, 0)]
    chain = ['base', 'a', 'b', 'c', 'base']
    mates = [m for i, p in enumerate(corners) for m in hinge(chain[i], chain[i + 1], p, tag=i)]
    with pytest.raises(ModelError, match='closed loop'):
        find_joints(assembly(mates, a=1, b=1, c=1))


def test_unknown_mate_is_refused():
    cad = assembly([mate('gears', 'gear', entity('base', 'cylinder'), entity('arm', 'cylinder'))], arm=1)
    with pytest.raises(ModelError, match='gears.*not supported'):
        find_joints(cad)


def test_unfixed_assembly_is_refused():
    cad = assembly(hinge('base', 'arm', (0, 0, 0)), arm=1)
    cad['components']['base']['fixed'] = False
    with pytest.raises(ModelError, match='fix the base'):
        find_joints(cad)
