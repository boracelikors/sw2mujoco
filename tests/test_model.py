"""The MuJoCo model against hand-derived equations in Python. Needs no SolidWorks and no MATLAB."""
import json
import re

import mujoco
import numpy as np
import pytest

from sw2mujoco import checks, matlab, model, project, simulate
from sw2mujoco.cli import main
from sw2mujoco.errors import ModelError

L1, LC1, M1, I1, L2, LC2, M2, I2 = .5, .25, 5, 5 * .29 / 12, .4, .2, 4, 4 * .17 / 12


def arm_terms(q, qd, missing_i2=False, coriolis_sign=1, g=9.81):
    """Textbook equations of the two-link arm: D, C qd, g and tip."""
    c2, h = np.cos(q[1]), -coriolis_sign * M2 * L1 * LC2 * np.sin(q[1])
    d12 = M2 * (LC2**2 + L1 * LC2 * c2) + (0 if missing_i2 else I2)
    d11 = M1 * LC1**2 + I1 + M2 * (L1**2 + LC2**2 + 2 * L1 * LC2 * c2) + I2
    g2 = M2 * LC2 * g * np.cos(q.sum())
    return (np.array([[d11, d12], [d12, M2 * LC2**2 + I2]]),
            np.array([h * qd[1] * (2 * qd[0] + qd[1]), -h * qd[0]**2]),
            np.array([(M1 * LC1 + M2 * L1) * g * np.cos(q[0]) + g2, g2]),
            np.array([L1 * np.cos(q[0]) + L2 * np.cos(q.sum()), L1 * np.sin(q[0]) + L2 * np.sin(q.sum())]))


def build(folder):
    setup = project.load(folder / 'project.toml')
    out = folder / 'sw2mujoco_out'
    robot = model.build_robot(json.loads((out / 'cad.json').read_text(encoding='utf-8')), out, setup)
    values = matlab.read_parameters(setup)
    path = model.write_mjcf(robot, setup, values.number, out)
    return setup, robot, values, *model.load_mjcf(path, robot)


def compare(folder, **wrong):
    setup, robot, values, compiled, addresses = build(folder)
    q, qd = checks.random_poses(setup)
    terms = [arm_terms(a, b, **wrong) for a, b in zip(q, qd)]
    values.equations = {k: np.array(v) for k, v in zip(('inertia', 'coriolis', 'gravity', 'tip'), zip(*terms))}
    check = checks.equations(robot, setup, compiled, addresses, values, q, qd)
    return {r.name.split(' = ')[0]: r for r in check.rows}


def test_arm_matches_the_textbook_equations(example):
    rows = compare(example('two_link_arm'))
    assert len(rows) == 4
    assert max(r.error for r in rows.values()) < 1e-10


@pytest.mark.parametrize('wrong, term, entry', [
    (dict(missing_i2=True), 'inertia', '(1,2)'), (dict(coriolis_sign=-1), 'coriolis', ''),
    (dict(g=9.7), 'gravity', '')])
def test_wrong_equation_is_found_and_only_that_one(example, wrong, term, entry):
    rows = compare(example('two_link_arm'), **wrong)
    assert [k for k, r in rows.items() if not r.ok] == [term]
    assert entry in rows[term].note


@pytest.mark.parametrize('old, new, wrong', [
    ('up = "y"', 'up = "z"', {'gravity'}),
    ('damping = "B(2,2)"', 'axis = "-"', {'inertia', 'coriolis', 'gravity', 'tip'}),
    ('damping = "B(2,2)"', 'drawn_at = "0.1"', {'inertia', 'coriolis', 'gravity', 'tip'})])
def test_wrong_project_file_is_found(example, old, new, wrong):
    rows = compare(example('two_link_arm', [('project.toml', old, new)]))
    assert {k for k, r in rows.items() if not r.ok} == wrong


def test_swing_against_equations_and_energy(example):
    setup, robot, values, compiled, addresses = build(example('two_link_arm'))
    result = simulate.simulate(robot, compiled, addresses, setup.start, 2.0)
    b, h, x, path = np.array([5.4, 5.1]), .001, np.zeros(4), []

    def f(x):
        d, c, g, _ = arm_terms(x[:2], x[2:])
        return np.r_[x[2:], np.linalg.solve(d, -b * x[2:] - c - g)]

    for _ in range(2001):
        path.append(x[:2])
        k1 = f(x); k2 = f(x + h / 2 * k1); k3 = f(x + h / 2 * k2); k4 = f(x + h * k3)
        x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    values.swing = np.array(path)[::10]
    check = checks.swing(setup, result, values)
    assert check.ok and len(check.rows) == 3
    assert max(r.error for r in check.rows[:2]) < 1e-9
    values.swing = values.swing + .002
    assert not checks.swing(setup, result, values).ok


def test_controlled_motion_against_equations(example):
    """PD control of the arm, sampled every 5 ms, against the textbook equations in Python."""
    setup, robot, values, compiled, addresses = build(example('two_link_arm'))
    b, h, x = np.array([5.4, 5.1]), .001, np.zeros(4)
    q, torque, work, done = [], [], [], np.zeros(2)

    def controller(t, q, qd):
        return np.array([120, 40]) * ([np.sin(t), .5] - q) - np.array([25, 8]) * qd

    def f(x):
        d, c, g, _ = arm_terms(x[:2], x[2:])
        return np.r_[x[2:], np.linalg.solve(d, u - b * x[2:] - c - g)]

    for k in range(2001):
        if k % 5 == 0:
            u = controller(k * h, x[:2], x[2:])
        q.append(x[:2]), torque.append(u), work.append(done)
        k1 = f(x); k2 = f(x + h / 2 * k1); k3 = f(x + h / 2 * k2); k4 = f(x + h * k3)
        new = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        done, x = done + u * (new - x)[:2], new
    values.controlled, values.torque, values.work = (np.array(a)[::10] for a in (q, torque, work))

    result = simulate.simulate(robot, compiled, addresses, [0, 0], 2.0, controller, .005)
    np.testing.assert_allclose(result.torque[::10], values.torque, atol=1e-6)
    check = checks.controlled(setup, result, values)
    assert check.ok and len(check.rows) == 5
    assert max(r.error for r in check.rows[:4]) < 1e-9

    def wrong():
        return [i for i, r in enumerate(checks.controlled(setup, result, values).rows) if not r.ok]
    values.controlled[50, 1] += .002
    assert wrong() == [1]
    values.controlled[50, 1] -= .002
    values.work[:, 0] *= 1.01
    assert wrong() == [2]
    values.work[:, 0] /= 1.01
    result.friction *= 1.01
    assert wrong() == [4]


def test_motors_only_with_a_controller(example):
    folder = example('two_link_arm')
    compiled = build(folder)[3]
    assert [compiled.actuator(i).name for i in range(compiled.nu)] == ['q1', 'q2']
    text = (folder / 'project.toml').read_text(encoding='utf-8')
    before, _, after = text.partition('[matlab.controller]')
    (folder / 'project.toml').write_text(before + after[after.index('[simulation]'):], encoding='utf-8')
    assert build(folder)[3].nu == 0


def test_energy_check_notices_wrong_friction(example):
    setup, robot, values, compiled, addresses = build(example('cart_pole'))
    result = simulate.simulate(robot, compiled, addresses, setup.start, 2.0)
    assert checks.swing(setup, result, None).ok
    result.friction = result.friction * 1.01
    assert not checks.swing(setup, result, None).ok


def test_sliding_joint_and_tilted_drawing(example):
    """cart_pole is drawn at 30 degrees; the model must report 30 degrees there, not zero."""
    setup, robot, values, compiled, addresses = build(example('cart_pole'))
    assert [compiled.joint(n).type[0] for n in ('x', 'theta')] == [mujoco.mjtJoint.mjJNT_SLIDE,
                                                                  mujoco.mjtJoint.mjJNT_HINGE]
    np.testing.assert_allclose(compiled.qpos0[addresses], [0, np.pi / 6])
    data = mujoco.MjData(compiled)
    mujoco.mj_forward(compiled, data)
    np.testing.assert_allclose(data.body('pole').xipos - data.body('pole').xpos,
                               [.1396811 * .5, -.005, -.1396811 * np.sqrt(3) / 2], atol=1e-6)


def run(folder, *more):
    return main(['run', str(folder / 'project.toml'), '--no-cad', '--no-matlab', *more])


def test_command_without_matlab_says_what_was_not_checked(example, capsys):
    folder = example('two_link_arm')
    assert run(folder) == 0
    assert 'PASSED, but not everything was checked' in capsys.readouterr().out
    out = folder / 'sw2mujoco_out'
    written = (out / 'report.md').read_text(encoding='utf-8')
    assert written.count('**Not checked:**') == 2 and 'the controller is MATLAB code' in written
    assert not (out / 'controlled.csv').exists()
    assert (out / 'swing.mp4').stat().st_size > 10_000 and (out / 'swing.png').is_file()


@pytest.mark.parametrize('name, old, new, line', [
    ('m1', 'm1 = 5;', 'm1 = 5.05;', 'upper_arm.mass'),
    ('lc2', 'lc2 = l2/2;', 'lc2 = l2/3;', 'lower_arm.com'),
    ('I2', '(1/12)*m2', '(1/3)*m2', 'lower_arm.inertia'),
    ('l1', 'l1 = 0.5;', 'l1 = 0.51;', 'upper_arm.length')])
def test_wrong_parameter_stops_the_run(example, capsys, name, old, new, line):
    folder = example('two_link_arm', [('matlab/arm_parameters.m', old, new)])
    (folder / 'sw2mujoco_out/swing.mp4').write_text('left from an earlier run')
    assert run(folder) == 1
    printed = capsys.readouterr().out
    assert re.search(rf'WRONG {re.escape(line)} = {name}\b', printed) and 'FAILED' in printed
    assert '**WRONG**' in (folder / 'sw2mujoco_out/report.md').read_text(encoding='utf-8')
    assert not (folder / 'sw2mujoco_out/swing.mp4').exists()
    assert not (folder / 'sw2mujoco_out/robot.xml').exists()


def test_changed_drawing_is_noticed(example, capsys):
    folder = example('two_link_arm')
    with open(folder / 'two_link_arm.SLDASM', 'ab') as f:
        f.write(b'x')
    assert run(folder, '--no-video') == 0
    assert 'has changed since it was read' in capsys.readouterr().out


@pytest.mark.parametrize('old, new, message', [
    ('link = "lower_arm"', 'link = "forearm"', 'do not match the drawing'),
    ('tip = "tool_tip"', 'tip = "tool"', 'tip component "tool"'),
    ('"upper_arm.mass" = "m1"', '"arm.mass" = "m1"', 'no link "arm"'),
    ('"upper_arm.mass" = "m1"', '"upper_arm.weight" = "m1"', 'link.quantity'),
    ('up = "y"', 'upp = "y"', 'unknown setting'),
    ('start = [0, 0]', 'start = [0]', 'needs 2 values'),
    ('torque = "pd', 'torqe = "pd', 'unknown setting'),
    ('torque = "pd_controller(q, qd)"\n', '', '[matlab.controller] needs  torque'),
    ('duration = 4', 'start = [0]', '[matlab.controller] start needs 2 values'),
    ('duration = 4', 'sample_time = 0.0015', 'multiple of 0.001'),
    ('duration = 4', 'sample_time = 0', 'multiple of 0.001')])
def test_mistakes_in_the_project_file(example, capsys, old, new, message):
    assert run(example('two_link_arm', [('project.toml', old, new)])) == 2
    assert message in capsys.readouterr().err


def test_link_without_mass_is_refused(example, capsys):
    folder = example('two_link_arm')
    path = folder / 'sw2mujoco_out/cad.json'
    cad = json.loads(path.read_text(encoding='utf-8'))
    cad['components']['lower_arm']['mass'] = 0
    path.write_text(json.dumps(cad), encoding='utf-8')
    assert run(folder) == 2
    assert 'has no mass' in capsys.readouterr().err


def test_distance_that_should_be_zero(example):
    """Rounding is no mistake there, a tenth of a millimetre is."""
    setup, robot, values, *_ = build(example('two_link_arm'))
    setup.compare, values.values['0'] = {'upper_arm.com': '0'}, np.zeros((1, 1))
    joint = robot.joints[0]
    for offset, ok in ((1e-15, True), (1e-4, False)):
        robot.links['upper_arm'].com = joint.point + [offset, 0, .05]
        assert checks.parameters(robot, setup, values).ok is ok


@pytest.mark.parametrize('up', 'xyz')
def test_up_axis_of_the_drawing_points_up(example, up):
    folder = example('two_link_arm', [('project.toml', 'up = "y"', f'up = "{up}"')])
    compiled = build(folder)[3]
    data = mujoco.MjData(compiled)
    mujoco.mj_forward(compiled, data)
    np.testing.assert_allclose(data.body('drawing').xmat.reshape(3, 3)[:, 'xyz'.index(up)],
                               [0, 0, 1], atol=1e-12)


def test_combined_inertia_of_two_parts():
    """Two halves of a box must have the inertia of the whole box."""
    half = np.diag([.02**2 + .03**2, .05**2 + .03**2, .05**2 + .02**2]) * 1 / 12
    parts = {n: dict(mass=1.0, com=[x, 0, 0], inertia=half.tolist()) for n, x in (('a', -.025), ('b', .025))}
    link = model._combine('a', ['a', 'b'], dict(components=parts))
    whole = np.diag([.02**2 + .03**2, .1**2 + .03**2, .1**2 + .02**2]) * 2 / 12
    np.testing.assert_allclose(link.inertia, whole, atol=1e-15)
    assert link.mass == 2 and not link.com.any()
