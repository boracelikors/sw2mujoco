"""The URDF against robot.xml, against the textbook equations, and read by MATLAB's importrobot."""
import subprocess
import xml.etree.ElementTree as ET
from functools import partial
from types import SimpleNamespace

import mujoco
import numpy as np
import pytest

from conftest import build
from sw2mujoco import checks, matlab, mjcf, simulate, urdf
from sw2mujoco.cli import main
from sw2mujoco.joints import GROUND, Joint
from sw2mujoco.project import JointSetup, Project
from sw2mujoco.robot import Link, Robot
from test_model import arm_terms


def terms(robot, model, addresses, q, qd):
    return checks.mujoco_terms(robot, model, addresses, q, qd)


def assert_same(a, b, tolerance=1e-9):
    for key in a:
        np.testing.assert_allclose(a[key], b[key], atol=tolerance * max(1, np.abs(a[key]).max()),
                                   err_msg=key)


def rotation(rng):
    q, _ = np.linalg.qr(rng.normal(size=(3, 3)))
    return q * np.sign(np.linalg.det(q))


def random_robot(seed, up):
    """A tree of six links: joints of both types in any direction, drawn away from their zero."""
    rng = np.random.default_rng(seed)
    links, joints, origins = {GROUND: Link(GROUND, [], 0, np.zeros(3), np.zeros((3, 3)))}, [], {}
    origins[GROUND] = np.zeros(3)
    for i, parent in enumerate([GROUND, 'l0', 'l1', 'l1', 'l3', GROUND]):
        axis, turn = rng.normal(size=3), rotation(rng)
        links[f'l{i}'] = Link(f'l{i}', [], rng.uniform(.5, 3), rng.normal(size=3) * .3,
                              turn @ np.diag(rng.uniform(.02, .03, 3)) @ turn.T)
        origins[f'l{i}'] = rng.normal(size=3) * .3
        joints.append(Joint(parent, f'l{i}', 'slide' if i in (1, 5) else 'hinge',
                            axis / np.linalg.norm(axis), origins[f'l{i}']))
    robot = Robot(dict(components={}), None, links, joints, [f'q{i}' for i in range(6)],
                  tip=rng.normal(size=3), tip_link='l4', origins=origins)
    setup = Project(SimpleNamespace(), SimpleNamespace(stem='tree'), up, [], None, [
        JointSetup(f'q{i}', f'l{i}', str(rng.uniform(0, 2)), str(rng.uniform(-3, 3))) for i in range(6)])
    return robot, setup


@pytest.mark.parametrize('seed', range(5))
@pytest.mark.parametrize('up', [(1, 0, 0), (0, 1, 0), (0, 0, 1)], ids='xyz')
def test_any_tree_is_the_same_in_both_formats(tmp_path, seed, up):
    robot, setup = random_robot(seed, up)
    models = []
    for module in (mjcf, urdf):
        path = module.write(robot, setup, float, tmp_path)
        models.append(simulate.load(path, robot, True))
    rng = np.random.default_rng(seed)
    q, qd = rng.uniform(-3, 3, (2, 20, 6))
    assert_same(*(terms(robot, *m, q, qd) for m in models))
    for model, _ in models:
        assert model.nu == 6 and model.opt.timestep == .001
    swings = [simulate.simulate(robot, *m, q[0], .3) for m in models]
    np.testing.assert_allclose(swings[0].q, swings[1].q, atol=1e-8)
    np.testing.assert_allclose(swings[0].friction, swings[1].friction, rtol=1e-7)


def test_arm_matches_the_textbook_equations(example):
    setup, robot, _, model, addresses = build(example('two_link_arm'), urdf.write)
    q, qd = checks.random_poses(setup)
    ours = terms(robot, model, addresses, q, qd)
    ours['tip'] = ours['tip'][:, :2]
    book = zip(*[arm_terms(a, b) for a, b in zip(q, qd)])
    assert_same(ours, dict(zip(('inertia', 'coriolis', 'gravity', 'tip'), map(np.array, book))))


@pytest.mark.parametrize('name', ['two_link_arm', 'cart_pole'])
@pytest.mark.parametrize('package', [None, 'my_robot'])
def test_every_part_is_in_the_same_place(example, name, package):
    folder = example(name)
    places = []
    for write in (mjcf.write, partial(urdf.write, package=package)):
        _, robot, _, model, addresses = build(folder, write)
        data = mujoco.MjData(model)
        data.qpos[addresses] = [.4, 1.1]
        mujoco.mj_forward(model, data)
        places.append({model.geom(i).name: (data.geom_xpos[i], data.geom_xmat[i], model.geom_rgba[i])
                       for i in range(model.ngeom)})
    assert set(places[0]) == set(places[1]) == set(robot.cad['components'])
    for part, place in places[0].items():
        for a, b in zip(place, places[1][part]):
            np.testing.assert_allclose(a, b, atol=1e-7, err_msg=part)


def test_what_other_programs_need(example):
    """A tree with one root, meshes that exist, and the limits that a URDF demands."""
    folder = example('cart_pole')
    setup, robot, values, *_ = build(folder)
    path = urdf.write(robot, setup, values.number, folder / 'u', None, True)
    root = ET.parse(path).getroot()
    links = {link.get('name') for link in root.iter('link')}
    children = [j.find('child').get('link') for j in root.iter('joint')]
    parents = {j.find('parent').get('link') for j in root.iter('joint')}
    assert links - set(children) == {'world'} and len(children) == len(set(children))
    assert parents <= links and set(children) <= links
    meshes = [m.get('filename') for m in root.iter('mesh')]
    assert len(meshes) == 2 * 3 and all((path.parent / m).is_file() for m in meshes)
    joints = {j.get('name'): j for j in root.iter('joint')}
    assert joints['x'].get('type') == 'prismatic' and joints['theta'].get('type') == 'continuous'
    limit = joints['x'].find('limit')
    assert (limit.get('lower'), limit.get('upper')) == ('-0.44', '0.44')
    assert float(limit.get('effort')) > 0 and float(limit.get('velocity')) > 0


def test_limits_are_written_but_do_not_change_the_check(example, capsys):
    folder = example('two_link_arm', [('project.toml', 'damping = "B(2,2)"',
                                       'damping = "B(2,2)"\nlimits = [-0.1, 2]')])
    for command, file in (('urdf', 'robot.urdf'), ('mujoco', 'robot.xml')):
        assert main([command, str(folder), '--no-cad', '--no-matlab',
                     *(['--no-video'] if command == 'mujoco' else [])]) == 0
        assert 'q2 leaves its limits in the motion "swing"' in capsys.readouterr().out
        model = mujoco.MjModel.from_xml_path(str(folder / 'sw2mujoco_out' / command / file))
        assert model.joint('q2').limited[0] and not model.joint('q1').limited[0]
        np.testing.assert_allclose(model.joint('q2').range, [-.1, 2])


def test_command(example, capsys, monkeypatch):
    folder = example('cart_pole', [('project.toml', 'limits = [-0.44, 0.44]', '')])
    monkeypatch.chdir(folder)
    assert main(['urdf', '--no-cad', '--no-matlab', '--package', 'cart']) == 0
    printed = capsys.readouterr().out
    assert 'x slides and has no limits' in printed and 'not everything was checked' in printed
    out = folder / 'sw2mujoco_out/urdf'
    assert sorted(p.name for p in out.iterdir()) == ['meshes', 'report.md', 'robot.urdf']
    assert 'filename="package://cart/meshes/pole.stl"' in (out / 'robot.urdf').read_text(encoding='utf-8')


def test_wrong_parameter_leaves_no_urdf(example, capsys):
    folder = example('two_link_arm', [('matlab/arm_parameters.m', 'm1 = 5;', 'm1 = 5.05;')])
    assert main(['urdf', str(folder), '--no-cad', '--no-matlab']) == 1
    out = folder / 'sw2mujoco_out/urdf'
    assert [p.name for p in out.rglob('*') if p.is_file()] == ['report.md']


@pytest.mark.parametrize('pitch', [0, 1, np.pi / 2, -np.pi / 2])
def test_roll_pitch_yaw(pitch):
    def turn(rpy):
        x, y, z = (urdf._rotation(axis, angle) for axis, angle in zip(np.eye(3), rpy))
        return z @ y @ x
    whole = turn([.3, pitch, -2])
    np.testing.assert_allclose(turn(urdf._rpy(whole)), whole, atol=1e-12)


needs_matlab = pytest.mark.skipif(not matlab.available(), reason='MATLAB is not installed')
IMPORTROBOT = """
if isempty(which('importrobot')), fprintf('missing'); return, end
r = importrobot('%s', 'MeshPath', {'%s'}, 'DataFormat', 'column'); r.Gravity = [0 0 -9.81];
f = fopen('out.txt', 'w');
names = cellfun(@(b) b.Joint.Name, r.Bodies, 'UniformOutput', false);
fprintf(f, '%%s ', names{cellfun(@(b) ~strcmp(b.Joint.Type, 'fixed'), r.Bodies)}); fprintf(f, '\\n');
Q = readmatrix('q.txt'); n = size(Q, 2) / 2;
for k = 1:size(Q, 1)
  q = Q(k, 1:n)'; qd = Q(k, n+1:end)';
  T = getTransform(r, q, '%s', 'base_link');
  fprintf(f, '%%.17g ', massMatrix(r, q), velocityProduct(r, q, qd), gravityTorque(r, q), T(1:3, 4));
  fprintf(f, '\\n');
end
fclose(f);
"""


@needs_matlab
@pytest.mark.parametrize('name', ['two_link_arm', 'cart_pole', 'tree'])
def test_matlab_reads_the_same_robot(example, tmp_path, name):
    """importrobot of the Robotics System Toolbox shares no code with this package or MuJoCo."""
    if name == 'tree':
        robot, setup = random_robot(7, (1, 0, 0))
        path = urdf.write(robot, setup, float, tmp_path)
        model, addresses = simulate.load(path, robot, False)
    else:
        folder = example(name)
        setup, robot, values, model, addresses = build(folder, urdf.write)
        path = folder / 'model/robot.urdf'
    n = len(robot.names)
    q, qd = np.random.default_rng(1).uniform(-3, 3, (2, 10, n))
    end = 'tip' if robot.tip is not None else robot.joints[-1].child

    def matlab_run(q, qd):
        np.savetxt(tmp_path / 'q.txt', np.hstack([q, qd]), fmt='%.17g')
        (tmp_path / 'readit.m').write_text(
            IMPORTROBOT % (path.as_posix(), (path.parent / 'meshes').as_posix(), end))
        done = subprocess.run([*matlab._command()[:2], 'readit'], cwd=tmp_path, capture_output=True,
                              text=True, errors='replace')
        if 'missing' in done.stdout:
            pytest.skip('MATLAB has no Robotics System Toolbox')
        assert done.returncode == 0, done.stdout + done.stderr
        first, *rows = (tmp_path / 'out.txt').read_text().splitlines()
        return first.split(), np.array([row.split() for row in rows], float)

    order, rows = matlab_run(q, qd)          # MATLAB may put the joints in another order
    index = [order.index(j) for j in robot.names]
    ours = terms(robot, model, addresses, q[:, index], qd[:, index])
    theirs = dict(inertia=rows[:, :n * n].reshape(-1, n, n)[:, index][:, :, index],
                  coriolis=rows[:, n * n:][:, :n][:, index],
                  gravity=rows[:, n * n + n:][:, :n][:, index])
    if robot.tip is not None:
        theirs['tip'] = rows[:, -3:]
    else:
        del ours['tip']
    assert_same(theirs, ours)
