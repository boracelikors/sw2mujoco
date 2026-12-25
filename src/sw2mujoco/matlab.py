"""Get parameters and equations out of the user's own MATLAB files.

With MATLAB installed, MATLAB itself runs the files: the parameters, the equations of motion at
random poses, and simulations with those equations. The user's controller also runs in MATLAB,
even when it moves the MuJoCo model. Nothing is re-typed or translated.

Without MATLAB, a small reader understands plain parameter files (numbers, + - * / ^, matrices).
Then only the parameters can be compared, and the report says that the equations were not checked.
"""
import ast
import re
import shutil
import socket
import subprocess
import tempfile
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .errors import ModelError, NeedsMatlab
from .project import STEP


@dataclass
class MatlabResult:
    source: str
    values: dict                             # expression -> array
    equations: dict = field(default_factory=dict)    # name -> (poses, rows, columns)
    swing: np.ndarray | None = None          # (samples, joints), every 10th step
    controlled: np.ndarray | None = None     # the same with the controller
    torque: np.ndarray | None = None         # of the controller, at the same samples
    work: np.ndarray | None = None           # done by each motor so far, J
    version: str = ''

    def number(self, expression):
        v = self.values[expression]
        if v.size != 1 or not np.isfinite(v).all():
            raise ModelError(f'MATLAB expression "{expression}" is not a single number: {v}')
        return float(v.ravel()[0])

    def curves(self, motion):
        """MATLAB's joint positions and motor torques of a motion, None where there are none."""
        return (self.controlled, self.torque) if motion == 'controlled' else (self.swing, None)


def available():
    return shutil.which('matlab') is not None


def parameter_text(project):
    """The parameter file up to stop_before, without commands that wipe the workspace."""
    path = project.matlab / project.parameters
    if not path.is_file():
        raise ModelError(f'MATLAB parameter file not found: {path}')
    kept, stopped = [], False
    for line in _read(path).splitlines():
        code = line.split('%')[0].strip().rstrip(';,').strip()
        if project.stop_before and code == project.stop_before:
            stopped = True
            break
        if not re.fullmatch(r'(clear|clearvars|close|clc)\b[\w\s]*', code):
            kept.append(line)
    if project.stop_before and not stopped:
        raise ModelError(f'{path.name} has no line "{project.stop_before}" (stop_before)')
    return '\n'.join(kept) + '\n'


def _read(path):
    data = path.read_bytes()
    try:
        return data.decode('utf-8-sig')
    except UnicodeDecodeError:
        return data.decode('latin-1')


# ---------- MATLAB itself ----------

def run(project, q, qd):
    """Run the project's MATLAB files at the poses q, qd (poses x joints) and simulate the motions."""
    with tempfile.TemporaryDirectory(prefix='sw2mujoco_') as work:
        work = Path(work)
        _prepare(project, work, _script(project, q, qd))
        done = subprocess.run(_command(), cwd=work, capture_output=True, text=True, errors='replace')
        out = work / 'sw2mj_out.txt'
        if done.returncode or not out.is_file():
            raise _stopped(done.stdout + done.stderr)
        return _parse(project, out.read_text())


def _command():
    return [shutil.which('matlab'), '-batch', 'sw2mj_main']


def _prepare(project, work, script):
    """Copy the user's files, so that the originals stay untouched, and add ours."""
    for path in sorted(project.matlab.iterdir()):
        if path.name.endswith(('.m', '.m.txt')):
            (work / path.name.removesuffix('.txt')).write_bytes(path.read_bytes())
    (work / 'sw2mj_parameters.m').write_text(parameter_text(project), encoding='utf-8')
    (work / 'sw2mj_main.m').write_text(script, encoding='utf-8')


def _stopped(output):
    lines = output.strip().splitlines()[-15:]
    return ModelError('MATLAB stopped with an error:\n  ' + '\n  '.join(lines))


def _script(project, q, qd):
    def matrix(a):
        return '[' + '; '.join(' '.join(f'{x:.17g}' for x in row) for row in np.atleast_2d(a)) + ']'

    eq = project.equations
    s = ["evalc('sw2mj_parameters');", "sw2mj_f = fopen('sw2mj_out.txt', 'w');",
         "sw2mj_put = @(name, v) fprintf(sw2mj_f, '%s %d %d%s\\n', name, size(v,1), size(v,2), "
         "sprintf(' %.17g', double(v)));",
         "fprintf(sw2mj_f, 'version %s\\n', version);"]
    s += [f"sw2mj_put('value:{i}', {e});" for i, e in enumerate(project.expressions)]
    if eq:
        s += [f'sw2mj_Q = {matrix(q.T)};', f'sw2mj_QD = {matrix(qd.T)};',
              f'for sw2mj_k = 1:{len(q)}', '  q = sw2mj_Q(:, sw2mj_k); qd = sw2mj_QD(:, sw2mj_k);']
        s += [f"  sw2mj_put(sprintf('{name}:%d', sw2mj_k-1), {e});" for name, e in eq.items()]
        s += ['end', *_motion(project, 'swing', project.start, project.duration)]
        if project.controller:
            s += _motion(project, 'controlled', project.controller.start,
                         project.controller.duration, project.controller)
    return '\n'.join([*s, 'fclose(sw2mj_f);', ''])


def _motion(project, name, start, duration, controller=None):
    """MATLAB code of a simulation with the user's equations, 4th-order Runge-Kutta."""
    n, eq = len(project.joints), project.equations
    damping = '; '.join(f'({j.damping})' for j in project.joints)
    # without a start the motion begins in the drawn pose, which only MATLAB can evaluate
    begin = '; '.join([f'{x:.17g}' for x in start] if start else
                      [f'({j.drawn_at})' for j in project.joints])
    s = [f'sw2mj_x = [{begin}; zeros({n}, 1)]; sw2mj_h = {STEP}; sw2mj_W = zeros({n}, 1);',
         f'sw2mj_B = [{damping}]; sw2mj_K = zeros({2 * n}, 4); sw2mj_w = [0 .5 .5 1];',
         f'sw2mj_u = zeros({n}, 1);', f'for sw2mj_i = 0:{round(duration / STEP)}']
    if controller:
        s += [f'  if mod(sw2mj_i, {round(controller.sample_time / STEP)}) == 0',
              f'    t = sw2mj_i * sw2mj_h; q = sw2mj_x(1:{n}); qd = sw2mj_x({n + 1}:end);',
              *_torque(controller, n), '  end']
    return s + [
        f"  if mod(sw2mj_i, 10) == 0, sw2mj_put('{name}', "
        f"[sw2mj_x(1:{n})'; sw2mj_u'; sw2mj_W']); end",
        '  for sw2mj_s = 1:4',
        '    sw2mj_y = sw2mj_x;',
        '    if sw2mj_s > 1, sw2mj_y = sw2mj_x + '
        'sw2mj_h * sw2mj_w(sw2mj_s) * sw2mj_K(:, sw2mj_s-1); end',
        f'    q = sw2mj_y(1:{n}); qd = sw2mj_y({n + 1}:end);',
        f'    sw2mj_r = sw2mj_u - sw2mj_B .* qd - reshape({eq["gravity"]}, [], 1) '
        f'- reshape({eq["coriolis"]}, [], 1);',
        f'    sw2mj_K(:, sw2mj_s) = [qd; ({eq["inertia"]}) \\ sw2mj_r];',
        '  end',
        '  sw2mj_y = sw2mj_x; sw2mj_x = sw2mj_x + sw2mj_h / 6 * (sw2mj_K * [1; 2; 2; 1]);',
        f'  sw2mj_W = sw2mj_W + sw2mj_u .* (sw2mj_x(1:{n}) - sw2mj_y(1:{n}));',
        'end']


def _torque(controller, n):
    """MATLAB code: torque sw2mj_u of the user's controller at t, q, qd."""
    return [f'sw2mj_u = reshape(double({controller.torque}), [], 1);',
            f"if numel(sw2mj_u) ~= {n}, error('the controller must return {n} value(s), one per "
            "joint, but it returned %d', numel(sw2mj_u)); end",
            "if ~all(isfinite(sw2mj_u)), error('the controller returned %s at t = %g s', "
            "mat2str(sw2mj_u', 4), t); end"]


def _parse(project, text):
    values, equations, version = {}, {}, ''
    motions = dict(swing=[], controlled=[])
    for line in text.splitlines():
        name, *rest = line.split(' ')
        if name == 'version':
            version = ' '.join(rest)
            continue
        rows, columns = int(rest[0]), int(rest[1])
        array = np.array(rest[2:], float).reshape(columns, rows).T
        key, _, index = name.partition(':')
        if key == 'value':
            values[project.expressions[int(index)]] = array
        elif key in motions:
            motions[key].append(array)       # rows: position, torque, work
        else:
            equations.setdefault(key, []).append(array)
    out = MatlabResult('MATLAB', values, {k: np.array(v) for k, v in equations.items()},
                       version=version)
    if motions['swing']:
        out.swing = np.array(motions['swing'])[:, 0]
    if motions['controlled']:
        out.controlled, out.torque, out.work = np.array(motions['controlled']).swapaxes(0, 1)
    return out


class LiveController:
    """The user's controller, running in MATLAB while MuJoCo simulates: torque = live(t, q, qd).

    It is a new MATLAB process, so a controller with memory (persistent or global variables) starts
    from the beginning, as in the MATLAB simulation. The two talk through a local socket. MATLAB's
    end of it is a Java socket, because tcpclient needs 30 ms for every answer and Java 0.2 ms.
    """

    def __init__(self, project):
        self.project, self.n = project, len(project.joints)

    def __enter__(self):
        self.folder = tempfile.TemporaryDirectory(prefix='sw2mujoco_', ignore_cleanup_errors=True)
        work = Path(self.folder.name)
        self.connection = self.process = None
        # a file, not a pipe: a controller that prints at every step would fill a pipe and stop
        self.log = open(work / 'sw2mj_log.txt', 'wb')
        try:
            with socket.create_server(('127.0.0.1', 0)) as server:
                _prepare(self.project, work, self._script(server.getsockname()[1]))
                self.process = subprocess.Popen(_command(), cwd=work, stdout=self.log,
                                                stderr=subprocess.STDOUT)
                server.settimeout(0.5)
                while self.connection is None:
                    try:
                        self.connection = server.accept()[0]
                    except TimeoutError:
                        if self.process.poll() is not None:
                            raise _stopped(self._output()) from None
            self.connection.settimeout(None)
            self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except BaseException:
            self.__exit__()
            raise
        return self

    def _script(self, port):
        n = self.n
        return '\n'.join([
            "if ~usejava('jvm'), error('the controller check needs a MATLAB with Java'); end",
            "evalc('sw2mj_parameters');",
            f'sw2mj_s = java.net.Socket("127.0.0.1", {port}); sw2mj_s.setTcpNoDelay(true);',
            'sw2mj_in = java.io.DataInputStream(java.io.BufferedInputStream(sw2mj_s.getInputStream()));',
            'sw2mj_out = java.io.DataOutputStream(java.io.BufferedOutputStream('
            'sw2mj_s.getOutputStream()));',
            'while true',
            f'  sw2mj_v = zeros({2 * n + 1}, 1);',
            f'  for sw2mj_i = 1:{2 * n + 1}, sw2mj_v(sw2mj_i) = sw2mj_in.readDouble(); end',
            '  if isnan(sw2mj_v(1)), break, end',
            f'  t = sw2mj_v(1); q = sw2mj_v(2:{n + 1}); qd = sw2mj_v({n + 2}:end);',
            *_torque(self.project.controller, n),
            f'  for sw2mj_i = 1:{n}, sw2mj_out.writeDouble(sw2mj_u(sw2mj_i)); end',
            '  sw2mj_out.flush();',
            'end', ''])

    def __call__(self, t, q, qd):
        try:
            self.connection.sendall(np.concatenate([[t], q, qd]).astype('>f8').tobytes())
            answer = self.connection.recv(8 * self.n, socket.MSG_WAITALL)
        except OSError:
            answer = b''
        if len(answer) < 8 * self.n:         # MATLAB has stopped; its message says why
            self.process.wait()
            raise _stopped(self._output())
        return np.frombuffer(answer, '>f8').astype(float)

    def _output(self):
        return Path(self.log.name).read_text(errors='replace')

    def __exit__(self, *_):
        if self.connection is not None:
            try:
                self.connection.sendall(np.full(2 * self.n + 1, np.nan).astype('>f8').tobytes())
            except OSError:
                pass                         # MATLAB has already stopped
            self.connection.close()
        if self.process is not None:
            try:
                self.process.wait(30)
            except subprocess.TimeoutExpired:
                self.process.kill()
        self.log.close()
        self.folder.cleanup()


# ---------- without MATLAB ----------

_FUNCTIONS = {'sin': np.sin, 'cos': np.cos, 'tan': np.tan, 'sqrt': np.sqrt, 'abs': np.abs,
              'exp': np.exp, 'deg2rad': np.deg2rad, 'diag': np.diag,
              'eye': lambda n: np.eye(int(n)), 'zeros': lambda *n: np.zeros([int(i) for i in n]),
              'ones': lambda *n: np.ones([int(i) for i in n])}
_BLOCKS = r'(if|for|while|switch|function|try|parfor)\b'


def read_parameters(project):
    """Evaluate the project's constant expressions with the built-in reader."""
    variables, unread = {}, {}
    read_variables(project, variables, unread)
    values = {}
    for expression in project.expressions:
        try:
            values[expression] = np.atleast_2d(np.asarray(evaluate(expression, variables), float))
        except ModelError as e:
            why = [f'{n}: {w}' for n, w in unread.items() if re.search(rf'\b{n}\b', expression)]
            raise ModelError(f'cannot read "{expression}" from {project.parameters} without '
                             f'MATLAB: {"; ".join(why) or e}') from None
    return MatlabResult('built-in reader', values)


def read_variables(project, variables, unread):
    """Fill variables (name -> value) and unread (name -> reason) from the parameter file, line by
    line; stops with an error at the first line that only MATLAB can run."""
    variables['pi'] = np.pi
    text = re.sub(r'\.\.\.[^\n]*\n', ' ', parameter_text(project))   # continued lines
    for line in text.splitlines():
        line = line.split('%')[0].strip()
        if re.match(_BLOCKS, line):
            raise NeedsMatlab(project.parameters, line)
        for statement in _split(line, ';,'):
            m = re.fullmatch(r'([A-Za-z]\w*)\s*=(?!=)\s*(.+)', statement.strip())
            if not m:
                _refuse(statement.strip(), project)
                continue                     # global, format, a displayed value
            name, expression = m.groups()
            try:
                variables[name] = evaluate(expression, variables)
                unread.pop(name, None)
            except ModelError as e:
                variables.pop(name, None)
                unread[name] = str(e)


def _refuse(statement, project):
    """Stop at statements that may change a parameter in a way the reader cannot follow."""
    word = re.match(r'\w*', statement)[0]
    script = any((project.matlab / f'{word}{ext}').is_file() for ext in ('.m', '.m.txt'))
    if script or re.search(r'(?<![=~<>])=(?!=)', statement):
        raise NeedsMatlab(project.parameters, statement)


def _split(text, separators):
    """Split at the separators that are outside brackets."""
    parts, depth, current = [], 0, ''
    for ch in text:
        depth += (ch in '([{') - (ch in ')]}')
        if ch in separators and depth == 0:
            parts.append(current)
            current = ''
        else:
            current += ch
    return [p for p in [*parts, current] if p.strip()]


def evaluate(expression, variables):
    """Value of a simple MATLAB expression: numbers, variables, + - * / ^, [matrices], sin(...)."""
    expression = expression.strip()
    matrix = re.fullmatch(r'\[(.*)\]', expression, re.S)
    if matrix and '[' not in matrix[1]:
        rows = []
        for row in _split(matrix[1], ';'):
            # a blank separates two elements only if no operator stands next to it
            row = re.sub(r'\s*([*/^])\s*', r'\1', row.strip())
            row = re.sub(r'\s+([+-])\s+', r'\1', row)
            rows.append([np.asarray(evaluate(c, variables), float) for c in _split(row, ', \t')])
        if any(v.size != 1 for r in rows for v in r) or len({len(r) for r in rows}) > 1:
            raise ModelError(f'cannot read "{expression}"')
        return np.array([[v.item() for v in r] for r in rows])
    try:
        tree = ast.parse(expression.replace('.^', '^').replace('^', '**'), mode='eval').body
    except SyntaxError:
        raise ModelError(f'cannot read "{expression}"') from None
    return _value(tree, variables, expression)


def _value(node, variables, text):
    def value(x):
        return _value(x, variables, text)

    if isinstance(node, ast.Constant) and type(node.value) in (int, float):
        return float(node.value)
    if isinstance(node, ast.Name):
        if node.id in variables:
            return variables[node.id]
        raise ModelError(f'{node.id} is not known')
    if isinstance(node, ast.UnaryOp) and isinstance(node.op, (ast.USub, ast.UAdd)):
        return -value(node.operand) if isinstance(node.op, ast.USub) else value(node.operand)
    if isinstance(node, ast.BinOp):
        a, b = value(node.left), value(node.right)
        single = np.ndim(a) == 0 or np.ndim(b) == 0
        if isinstance(node.op, ast.Add):
            return a + b
        if isinstance(node.op, ast.Sub):
            return a - b
        if isinstance(node.op, ast.Mult):
            return a * b if single else a @ b
        if isinstance(node.op, ast.Div) and np.ndim(b) == 0:
            return a / b
        if isinstance(node.op, ast.Pow) and np.ndim(a) == np.ndim(b) == 0:
            # MATLAB: -2^2 = -4 as in Python, but 2^3^2 = (2^3)^2
            if isinstance(node.right, ast.BinOp) and isinstance(node.right.op, ast.Pow):
                raise ModelError(f'nested powers in "{text}"')
            return a ** b
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and not node.keywords:
        args = [value(a) for a in node.args]
        if node.func.id in variables:        # B(1,1) is indexing, counted from 1
            array = np.atleast_2d(variables[node.func.id])
            index = [int(a) - 1 for a in args]
            try:
                return float(array[tuple(index)] if len(index) == 2 else array.T.ravel()[index[0]])
            except IndexError:
                raise ModelError(f'index out of range in "{text}"') from None
        if node.func.id in _FUNCTIONS:
            return _FUNCTIONS[node.func.id](*args)
    raise ModelError(f'cannot read "{text}"')
