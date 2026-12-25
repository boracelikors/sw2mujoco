"""The whole chain with the real programs. Skipped where MATLAB or SolidWorks is missing."""
import json
import sys

import numpy as np
import pytest

from sw2mujoco import matlab, project
from sw2mujoco.cli import main
from conftest import EXAMPLES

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
    return main(['run', str(folder / 'project.toml'), '--no-video', *more])


@needs_matlab
@pytest.mark.parametrize('name', ['two_link_arm', 'cart_pole'])
def test_example_passes(example, capsys, name):
    assert run(example(name), '--no-cad') == 0
    printed = capsys.readouterr().out
    assert printed.count('largest difference') == 2 and '\nPASSED\n' in printed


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
    assert not (folder / 'sw2mujoco_out/robot.xml').exists()


@needs_matlab
def test_swing_starts_in_the_drawn_pose_if_no_start_is_given(example, capsys):
    folder = example('cart_pole', [('project.toml', 'start = [0, 2.5]\n', '')])
    assert run(folder, '--no-cad') == 0
    first = (folder / 'sw2mujoco_out/swing.csv').read_text().splitlines()[1]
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
    real = matlab.run(setup, np.zeros((1, 2)), np.zeros((1, 2)), setup.start).values
    own = matlab.read_parameters(setup).values
    assert set(real) == set(own)
    for key in real:
        np.testing.assert_allclose(own[key], real[key], rtol=1e-15)


@needs_solidworks
@pytest.mark.parametrize('name', ['two_link_arm', 'cart_pole'])
def test_drawing_gives_the_saved_reading(tmp_path, name):
    from sw2mujoco.solidworks import read_assembly
    new = read_assembly(EXAMPLES / name / f'{name}.SLDASM', tmp_path)
    old = json.loads((EXAMPLES / name / 'sw2mujoco_out/cad.json').read_text(encoding='utf-8'))
    assert [m['name'] for m in new['mates']] == [m['name'] for m in old['mates']]
    assert list(new['components']) == list(old['components'])
    for key, part in new['components'].items():
        for value in ('mass', 'com', 'inertia', 'origin', 'rotation'):
            np.testing.assert_allclose(part[value], old['components'][key][value], atol=1e-9)
        if part['mesh']:
            assert (tmp_path / part['mesh']).is_file()


@needs_solidworks
def test_missing_assembly(tmp_path, capsys):
    assert main(['inspect', str(tmp_path / 'nothing.SLDASM')]) == 2
    assert 'not found' in capsys.readouterr().err
