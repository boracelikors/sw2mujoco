"""The whole chain with the real programs. Skipped where MATLAB or SolidWorks is missing."""
import json
import sys
from pathlib import Path

import numpy as np
import pytest

from sw2mujoco import checks, matlab, project, simulate
from sw2mujoco.cli import main
from sw2mujoco.errors import ModelError
from conftest import DRAWING, EXAMPLES, build

needs_matlab = pytest.mark.skipif(not matlab.available(), reason='MATLAB is not installed')


def solidworks_running():
    if sys.platform != 'win32':
        return False
    import pythoncom
    import win32com.client
    try:
        win32com.client.GetActiveObject('SldWorks.Application')
        return True
    except pythoncom.com_error:
        return False


needs_solidworks = pytest.mark.skipif(not solidworks_running(), reason='SolidWorks is not running')


def run(folder, *more):
    return main(['mujoco', str(folder), '--no-video', *more])


@needs_matlab
@pytest.mark.parametrize('name', ['two_link_arm', 'cart_pole'])
def test_example_passes(example, capsys, name):
    folder = example(name)
    assert run(folder, '--no-cad') == 0
    printed = capsys.readouterr().out
    assert printed.count('largest difference') == 4 and '\nPASSED\n' in printed
    # the controllers do their job: the arm reaches its target, the pole stands upright
    end = np.loadtxt(folder / 'sw2mujoco_out/mujoco/controlled.csv', delimiter=',', skiprows=1)[-1, 1:3]
    np.testing.assert_allclose(end, dict(two_link_arm=[np.pi / 3, np.pi / 4], cart_pole=[0, np.pi])[name],
                               atol=1e-4)


@needs_matlab
@pytest.mark.parametrize('name', ['two_link_arm', 'cart_pole'])
def test_urdf_passes(example, capsys, name):
    """The URDF itself is loaded and moved, with the controller as well."""
    folder = example(name)
    assert main(['urdf', str(folder), '--no-cad']) == 0
    printed = capsys.readouterr().out
    assert printed.count('largest difference') == 4 and '\nPASSED\n' in printed
    assert 'warning' not in printed
    assert (folder / 'sw2mujoco_out/urdf/robot.urdf').is_file()


@needs_matlab
@pytest.mark.parametrize('name, file, old, new, wrong', [
    ('two_link_arm', 'matlab/inertia_matrix.m', '+ l1*lc2*c2) + I2', '+ l1*lc2*c2)', ['inertia']),
    ('two_link_arm', 'matlab/coriolis_matrix.m', 'h = -m2', 'h = m2', ['coriolis']),
    ('two_link_arm', 'matlab/gravity_vector.m', 'cos(q(1) + q(2))', 'cos(q(2))', ['gravity']),
    ('two_link_arm', 'matlab/tip_position.m', 'l1*sin(q(1)) + l2*sin(q(1) + q(2))',
     'l1*sin(q(1)) + l2*sin(q(2))', ['tip']),
    ('cart_pole', 'project.toml', 'coriolis = "[-mp', 'coriolis = "[mp', ['coriolis']),
    # 1 % of the small pole inertia, next to the 200 times larger entry of the cart
    ('cart_pole', 'project.toml', 'Ip+mp*lc^2', '1.01*Ip+mp*lc^2', ['inertia']),
    ('cart_pole', 'project.toml', 'drawn_at = "pi/6"', 'drawn_at = "-pi/6"',
     ['inertia', 'coriolis', 'gravity']),
])
def test_wrong_equation_stops_the_run(example, capsys, name, file, old, new, wrong):
    folder = example(name, [(file, old, new)])
    assert run(folder, '--no-cad') == 1
    printed = capsys.readouterr().out
    found = [line.split()[1] for line in printed.splitlines() if line.startswith('  WRONG')]
    assert found == wrong and 'Motion' not in printed
    assert not (folder / 'sw2mujoco_out/mujoco/robot.xml').exists()


@needs_matlab
def test_swing_starts_in_the_drawn_pose_if_no_start_is_given(example, capsys):
    folder = example('cart_pole', [('project.toml', 'start = [0, 2.5]\n', '')])
    assert run(folder, '--no-cad') == 0
    first = (folder / 'sw2mujoco_out/mujoco/swing.csv').read_text().splitlines()[1]
    assert float(first.split(',')[2]) == pytest.approx(np.pi / 6)


@needs_matlab
def test_one_joint(example, capsys):
    """With the elbow pose mate kept, the arm is a single rigid pendulum of two parts."""
    folder = example('two_link_arm')
    (folder / 'project.toml').write_text('''
[cad]
assembly = "two_link_arm.SLDASM"
up = "y"
pose_mates = ["Start_pose_q1_0"]
tip = "tool_tip"
[[joint]]
name = "q1"
link = "upper_arm"
damping = "B(1,1)"
[matlab]
folder = "matlab"
parameters = "arm_parameters.m"
gravity = "g_c"
[matlab.compare]
"upper_arm.mass" = "m1 + m2"
"upper_arm.length" = "l1 + l2"
[matlab.equations]
inertia = "I1 + m1*lc1^2 + I2 + m2*(l1 + lc2)^2"
coriolis = "0"
gravity = "(m1*lc1 + m2*(l1 + lc2))*g_c*cos(q)"
tip = "(l1 + l2)*[cos(q); sin(q)]"
tip_axes = "xy"
[simulation]
duration = 3
''', encoding='utf-8')
    assert run(folder, '--no-cad') == 0
    assert '\nPASSED\n' in capsys.readouterr().out


def with_controller(example, code, settings='duration = 2'):
    folder = example('two_link_arm', [('project.toml', 'pd_controller(q, qd)', 'mine(t, q, qd)'),
                                      ('project.toml', 'duration = 4', settings)])
    (folder / 'matlab/mine.m').write_text('function tau = mine(t, q, qd)\n' + code, encoding='utf-8')
    return folder


# integral action with memory, a moving target, output at every call, and a check of the call times
PID = """persistent sum calls
if isempty(calls), sum = [0; 0]; calls = 0; end
if abs(t - 0.004*calls) > 1e-9, error('called at %g s, call %d', t, calls); end
calls = calls + 1;
e = [0.5*sin(2*t); 0.3] - q;
sum = sum + e*0.004
tau = [200; 60].*e + [80; 30].*sum - [25; 8].*qd
"""
# sliding mode: the torque jumps at every step
SWITCHING = """target = [pi/3; pi/4];
tau = gravity_vector(q) + [40; 12].*sign(6*(target - q) - qd);
tau = tau';
"""


@needs_matlab
@pytest.mark.parametrize('code, settings', [
    (PID, 'duration = 2\nsample_time = 0.004\nstart = [0.2, -0.4]'), (SWITCHING, 'duration = 2')],
    ids=['pid', 'switching'])
def test_other_controllers(example, capsys, code, settings):
    folder = with_controller(example, code, settings)
    assert run(folder, '--no-cad') == 0
    assert '\nPASSED\n' in capsys.readouterr().out
    motion = np.loadtxt(folder / 'sw2mujoco_out/mujoco/controlled.csv', delimiter=',', skiprows=1)
    np.testing.assert_allclose(motion[0, 1:3], [.2, -.4] if 'start' in settings else [0, 0])


@needs_matlab
@pytest.mark.parametrize('code, message', [
    ('tau = 5;', 'must return 2 value(s), one per joint, but it returned 1'),
    ('tau = q/(t < 0.5);', 'the controller returned'),
    ('tau = no_such_gain*q;', 'no_such_gain')], ids=['size', 'infinite', 'error'])
def test_broken_controller(example, capsys, code, message):
    folder = with_controller(example, code, 'duration = 2\nstart = [0.1, 0.1]')
    assert run(folder, '--no-cad') == 2
    assert message in capsys.readouterr().err
    assert not (folder / 'sw2mujoco_out/mujoco/robot.xml').exists()


@needs_matlab
def test_live_controller_cleans_up(example):
    setup = project.load(with_controller(example, """if t > 1, error('too late'); end
tau = [t; 0] + 2*q - qd;""") / 'project.toml')
    with matlab.LiveController(setup) as live:
        work = live.folder.name
        np.testing.assert_array_equal(live(.5, np.array([1, 2]), np.array([3, 4])), [-.5, 0])
        with pytest.raises(ModelError, match='too late'):
            live(1.5, np.zeros(2), np.zeros(2))
    assert live.process.poll() is not None and not Path(work).exists()
    with pytest.raises(KeyError):
        with matlab.LiveController(setup) as live:
            raise KeyError('stopped by something else')
    assert live.process.poll() is not None and not Path(live.folder.name).exists()


@needs_matlab
def test_controlled_motion_of_a_wrong_model_is_found(example):
    """A 5 % heavier forearm sags below the pose that the controller holds in MATLAB."""
    setup, robot, _, compiled, addresses = build(example('two_link_arm'))
    result = matlab.run(setup, *checks.random_poses(setup))
    control = setup.controller
    for factor, ok in ((1, True), (1.05, False)):
        compiled.body('lower_arm').mass[0] *= factor
        with matlab.LiveController(setup) as live:
            motion = simulate.simulate(robot, compiled, addresses, control.start, control.duration,
                                       live, control.sample_time)
        assert checks.controlled(setup, motion, result).ok is ok


@needs_matlab
def test_error_in_a_matlab_file_is_shown(example, capsys):
    folder = example('two_link_arm', [('matlab/gravity_vector.m', 'g2 = ', 'g2 = no_such_thing*')])
    assert run(folder, '--no-cad') == 2
    assert 'no_such_thing' in capsys.readouterr().err


@needs_matlab
@pytest.mark.parametrize('name', ['two_link_arm', 'cart_pole'])
def test_built_in_reader_agrees_with_matlab(name):
    setup = project.load(EXAMPLES / name / 'project.toml')
    setup.equations = {}
    real = matlab.run(setup, np.zeros((1, 2)), np.zeros((1, 2))).values
    own = matlab.read_parameters(setup).values
    assert set(real) == set(own)
    for key in real:
        np.testing.assert_allclose(own[key], real[key], rtol=1e-15)


@needs_solidworks
@pytest.mark.parametrize('name', ['two_link_arm', 'cart_pole'])
def test_drawing_gives_the_saved_reading(tmp_path, name):
    from sw2mujoco.solidworks import read_assembly
    new = read_assembly(EXAMPLES / name / f'{name}.SLDASM', tmp_path)
    old = json.loads((EXAMPLES / name / DRAWING / 'cad.json').read_text(encoding='utf-8'))
    assert [m['name'] for m in new['mates']] == [m['name'] for m in old['mates']]
    assert list(new['components']) == list(old['components'])
    for key, part in new['components'].items():
        for value in ('mass', 'com', 'inertia', 'origin', 'rotation'):
            np.testing.assert_allclose(part[value], old['components'][key][value], atol=1e-9)
        if part['mesh']:
            assert (tmp_path / part['mesh']).is_file()


@needs_solidworks
def test_three_commands_from_drawing_to_urdf(tmp_path, capsys, monkeypatch):
    """What the README promises, in an empty folder and without the examples' project file."""
    monkeypatch.chdir(tmp_path)
    source = EXAMPLES / 'two_link_arm'
    assert main(['new', str(source / 'two_link_arm.SLDASM'), str(source / 'matlab/arm_parameters.m'),
                 '--pose-mate', 'Start_pose_q1_0', '--pose-mate', 'Start_pose_q2_0']) == 0
    path = tmp_path / 'project.toml'
    text = path.read_text(encoding='utf-8')
    for answer in ('B(1,1)', 'B(2,2)', 'lc2'):
        text = text.replace('"?"', f'"{answer}"', 1)
    path.write_text(text, encoding='utf-8')
    assert main(['urdf', '--no-matlab']) == 0
    assert (tmp_path / 'sw2mujoco_out/urdf/robot.urdf').is_file()


@needs_solidworks
def test_missing_assembly(tmp_path, capsys, monkeypatch):
    monkeypatch.chdir(tmp_path)
    assert main(['new', str(tmp_path / 'nothing.SLDASM')]) == 2
    assert 'not found' in capsys.readouterr().err
