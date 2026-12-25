"""sw2mujoco new: the first project file. Needs no SolidWorks and no MATLAB."""
import json
import tomllib

import pytest

from conftest import DRAWING
from sw2mujoco import new
from sw2mujoco.cli import main
from sw2mujoco.errors import ModelError

ARM = 'two_link_arm', 'arm_parameters.m', ['Start_pose_q1_0', 'Start_pose_q2_0']
CART = 'cart_pole', 'pole_on_cart.m', ['Drawn_pose_pole_30deg', 'Drawn_pose_cart_centre']


def write(folder, parameters, pose_mates):
    path = folder / 'project.toml'
    path.unlink()
    drawing = folder / DRAWING
    message = new.write(path, folder / f'{folder.name}.SLDASM',
                        json.loads((drawing / 'cad.json').read_text(encoding='utf-8')), drawing,
                        parameters and folder / 'matlab' / parameters, pose_mates)
    return path, message, tomllib.loads(path.read_text(encoding='utf-8'))


def test_finds_the_matlab_names_by_their_values(example):
    path, message, data = write(example(ARM[0]), *ARM[1:])
    assert [j['link'] for j in data['joint']] == ['upper_arm', 'lower_arm']
    assert data['matlab']['compare'] == {
        'upper_arm.mass': 'm1', 'upper_arm.length': 'l1', 'upper_arm.com': 'lc1',
        'upper_arm.inertia': 'I1', 'lower_arm.mass': 'm2', 'lower_arm.com': '?',
        'lower_arm.inertia': 'I2'}
    assert 'it could be w1 or lc2' in path.read_text(encoding='utf-8')
    assert data['matlab']['gravity'] == 'g_c' and 'answer the 3 "?"' in message


def test_slider_and_formulas(example):
    _, _, data = write(example(CART[0]), *CART[1:])
    assert data['matlab']['compare'] == {
        'cart.mass': 'mc', 'pole.mass': 'mp', 'pole.com': 'lc', 'pole.inertia': 'Ip'}


@pytest.mark.parametrize('command', ['urdf', 'mujoco'])
def test_from_nothing_to_a_model(example, capsys, command):
    folder = example(ARM[0])
    path, *_ = write(folder, *ARM[1:])
    options = [str(folder), '--no-cad', '--no-matlab', *(['--no-video'] if command == 'mujoco' else [])]
    assert main([command, *options]) == 2
    assert 'damping of q1, damping of q2, lower_arm.com' in capsys.readouterr().err
    text = path.read_text(encoding='utf-8')
    for answer in ('B(1,1)', 'B(2,2)', 'lc2'):
        text = text.replace('"?"', f'"{answer}"', 1)
    path.write_text(text, encoding='utf-8')
    assert main([command, *options]) == 0


def test_a_wrong_drawing_is_not_hidden(example):
    """A value that no variable has must be answered; it is never left out."""
    folder = example(ARM[0], [('matlab/arm_parameters.m', 'm2 = 4;', 'm2 = 4.1;')])
    path, _, data = write(folder, *ARM[1:])
    assert data['matlab']['compare']['lower_arm.mass'] == '?'
    assert '4 kg in the drawing; no variable has this value' in path.read_text(encoding='utf-8')


def test_without_matlab_files_nothing_is_left_to_answer(example, capsys):
    folder = example(ARM[0])
    path, message, data = write(folder, None, ARM[2])
    assert '"?"' not in path.read_text(encoding='utf-8') and 'matlab' not in data
    assert main(['urdf', str(folder), '--no-cad']) == 0
    assert 'nothing to compare the model with' in capsys.readouterr().out


def test_a_script_that_the_reader_cannot_finish(example):
    """The file starts a simulation in the middle; that line is offered as stop_before."""
    folder = example(ARM[0], [('matlab/arm_parameters.m', 'g_c = 9.81;', 'my_tester;  % go')])
    (folder / 'matlab/my_tester.m').write_text("error('must not run')")
    path, _, data = write(folder, *ARM[1:])
    assert data['matlab']['compare']['upper_arm.inertia'] == 'I1' and data['matlab']['gravity'] == '9.81'
    text = path.read_text(encoding='utf-8')
    assert '# stop_before = "my_tester"' in text
    path.write_text(text.replace('# stop_before', 'stop_before').replace('"?"', '"lc2"'), encoding='utf-8')
    assert main(['urdf', str(folder), '--no-cad', '--no-matlab']) == 0


def test_held_arm_and_existing_file(example, monkeypatch, capsys):
    with pytest.raises(ModelError, match='--pose-mate'):
        write(example(ARM[0]), ARM[1], [])
    folder = example(CART[0])
    monkeypatch.chdir(folder)
    before = (folder / 'project.toml').read_text(encoding='utf-8')
    assert main(['new', 'cart_pole.SLDASM']) == 2
    assert 'already exists' in capsys.readouterr().err
    assert (folder / 'project.toml').read_text(encoding='utf-8') == before


def test_view_opens_what_is_there(example, monkeypatch, capsys):
    import mujoco.viewer
    opened = []
    monkeypatch.setattr(mujoco.viewer, 'launch', lambda model: opened.append(model.nu))
    folder = example(ARM[0])
    assert main(['view', str(folder)]) == 2
    assert 'not found' in capsys.readouterr().err
    assert main(['urdf', str(folder), '--no-cad', '--no-matlab']) == 0
    assert main(['view', str(folder)]) == 0
    assert main(['mujoco', str(folder), '--no-cad', '--no-matlab', '--no-video']) == 0
    assert main(['view', str(folder)]) == 0
    assert main(['view', str(folder / 'sw2mujoco_out/urdf/robot.urdf')]) == 0
    assert opened == [0, 2, 0]               # only robot.xml has motors
