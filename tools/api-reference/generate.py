"""Build the sr.robot3 API reference (docs/api/index.html) from the library's source.

Starts at Robot and follows every public property and method to the classes they
return, so anything robot code can reach is listed. Run from anywhere:

    python3 tools/api-reference/generate.py
"""
import ast
import html
import re
import subprocess
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
LIB = REPO / 'psc-sr-robot3' / 'sr' / 'robot3'
OUT = REPO / 'docs' / 'api' / 'index.html'
NOTES = Path(__file__).with_name('descriptions.txt')

# Student Robotics boards that PSC kits don't use, and the KCH hat.
EXCLUDE = {'KCH', 'PowerBoard', 'MotorBoard', 'ServoBoard', 'Motor', 'Servo', 'Outputs', 'Output',
           'BatterySensor', 'Piezo', 'StartButton', 'UserLED', 'PowerOutputPosition', 'LED',
           'BoardIdentity', 'BoardInfo', 'Board', 'BoardManager',
           'CP2112Bus'}  # the servo board's own bus, not handed to robot code
# Used by the library itself to set boards up, not by robot code
INTERNAL = {'get_board_type', 'identify', 'from_webots_camera', 'from_id', 'from_april_vision_marker'}
# Robot() arguments for Student Robotics' boards
HIDDEN_ARGS = {'manual_boards', 'no_powerboard'}
EXCLUDE_MEMBERS = {('Robot', 'kch'), ('Robot', 'power_board'), ('Robot', 'motor_board'), ('Robot', 'motor_boards')}
EXCLUDE_EXPORTS = {'LED_A', 'LED_B', 'LED_C', 'OUT_FIVE_VOLT', 'OUT_H0', 'OUT_H1', 'OUT_L0', 'OUT_L1', 'OUT_L3'}

GROUPS = [
    ('Robot', ['Robot']),
    ('Brain board', ['Brain', 'BrainPins', 'BrainPin', 'BrainLED', 'Buzzer', 'BrainStartButton', 'BrainBatterySensor']),
    ('Motors', ['DCMotor', 'Stepper', 'BrainStepper', 'ArduinoStepper']),
    ('Arduino', ['Arduino', 'Pin', 'ArduinoServo']),
    ('I2C and servo drivers', ['I2CBus', 'SoftwareI2CBus', 'ArduinoI2CBus', 'CP2112Bus', 'I2CDevice', 'ServoDriver', 'ServoPorts', 'DriverServo', 'USBServoBoard']),
    ('Cameras and markers', ['AprilCamera', 'Marker', 'Position', 'Orientation', 'PixelCoordinates', 'Coordinates']),
    ('Gamepads', ['Gamepad', 'GamepadSnapshot']),
    ('Bus servos', ['BusServoAdapter', 'BusServo']),
    ('Serial devices', ['RawSerial', 'RawSerialDevice']),
]

# ---------------------------------------------------------------- reading the code
def doc_of(node):
    return ast.get_docstring(node) or ''

CLEAN = [
    # PSC kits get current firmware, so the reference doesn't describe older versions
    (r';\s*[^;()]*before firmware version \d+', ''),
    (r'\s*\((?:firmware version|needs firmware version) \d+(?: and later| or later)?\)', ''),
    (r'With firmware version \d+ or later, t', 'T'),
]
DROP = re.compile(r'firmware (?:before )?version \d|before firmware version \d|Needs firmware version|[Oo]lder firmware|\bSR\b|Student Robotics|power board|motor board', re.I)

def clean(text):
    for pat, rep in CLEAN:
        text = re.sub(pat, rep, text)
    sentences = re.split(r'(?<=[.!?])\s+(?=[A-Z`(:])', text)
    return ' '.join(x for x in sentences if not DROP.search(x)).strip()

def parse_doc(text):
    """Split a Sphinx-style docstring into description, params, returns and raises."""
    desc, params, returns, raises, cur = [], {}, '', [], None
    for line in text.split('\n'):
        s = line.strip()
        m = re.match(r':param\s+(?:\S+\s+)?(\w+):\s*(.*)', s)
        if m:
            cur = ('p', m.group(1)); params[m.group(1)] = m.group(2); continue
        m = re.match(r':returns?:\s*(.*)', s)
        if m:
            cur = ('r',); returns = m.group(1); continue
        m = re.match(r':raises?\s+([\w.]+):\s*(.*)', s)
        if m:
            cur = ('x', len(raises)); raises.append([m.group(1), m.group(2)]); continue
        if re.match(r':(type|rtype)\b', s):
            cur = None; continue
        if cur and s:
            if cur[0] == 'p': params[cur[1]] += ' ' + s
            elif cur[0] == 'r': returns += ' ' + s
            elif cur[0] == 'x': raises[cur[1]][1] += ' ' + s
            continue
        if cur and not s:
            cur = None; continue
        desc.append(line)
    paras = [clean(' '.join(p.split())) for p in '\n'.join(desc).strip().split('\n\n') if p.strip()]
    return {'desc': [p for p in paras if p], 'params': {k: clean(v) for k, v in params.items()},
            'returns': clean(returns.strip()), 'raises': [[x, clean(y)] for x, y in raises]}

def unparse(n):
    return ast.unparse(n) if n is not None else ''

def arguments(fn):
    a, out = fn.args, []
    pos = a.posonlyargs + a.args
    defaults = [None] * (len(pos) - len(a.defaults)) + list(a.defaults)
    for arg, d in zip(pos, defaults):
        out.append({'name': arg.arg, 'type': unparse(arg.annotation), 'default': unparse(d) if d is not None else None, 'kw': False})
    if a.vararg:
        out.append({'name': '*' + a.vararg.arg, 'type': unparse(a.vararg.annotation), 'default': None, 'kw': False})
    elif a.kwonlyargs:
        out.append({'name': '*', 'type': '', 'default': None, 'kw': False, 'star': True})
    for arg, d in zip(a.kwonlyargs, a.kw_defaults):
        out.append({'name': arg.arg, 'type': unparse(arg.annotation), 'default': unparse(d) if d is not None else None, 'kw': True})
    if a.kwarg:
        out.append({'name': '**' + a.kwarg.arg, 'type': unparse(a.kwarg.annotation), 'default': None, 'kw': True})
    return [x for x in out if x['name'] not in ('self', 'cls')]

classes, functions, exports = {}, {}, {}
for path in sorted(LIB.glob('*.py')):
    tree = ast.parse(path.read_text())
    rel = path.relative_to(REPO.parent if False else REPO).as_posix()
    for node in tree.body:
        if isinstance(node, ast.ClassDef):
            c = {'name': node.name, 'file': rel, 'line': node.lineno, 'bases': [unparse(b) for b in node.bases],
                 'doc': doc_of(node), 'members': {}, 'fields': []}
            for m in node.body:
                if isinstance(m, (ast.FunctionDef, ast.AsyncFunctionDef)):
                    decs = [unparse(d) for d in m.decorator_list]
                    if any(d.endswith('.setter') for d in decs):
                        if m.name in c['members']: c['members'][m.name]['setter'] = True
                        continue
                    kind = 'property' if any('property' in d for d in decs) else 'classmethod' if 'classmethod' in decs else 'staticmethod' if 'staticmethod' in decs else 'method'
                    if 'overload' in ' '.join(decs):
                        continue
                    c['members'][m.name] = {'name': m.name, 'kind': kind, 'args': arguments(m), 'returns': unparse(m.returns),
                                            'doc': doc_of(m), 'line': m.lineno, 'setter': False, 'owner': node.name}
                elif isinstance(m, ast.AnnAssign) and isinstance(m.target, ast.Name):
                    c['fields'].append({'name': m.target.id, 'type': unparse(m.annotation), 'value': unparse(m.value) if m.value else None, 'line': m.lineno})
                elif isinstance(m, ast.Assign) and len(m.targets) == 1 and isinstance(m.targets[0], ast.Name):
                    c['fields'].append({'name': m.targets[0].id, 'type': '', 'value': unparse(m.value), 'line': m.lineno})
            # attribute docs: a string straight after a field
            for i, m in enumerate(node.body[:-1]):
                nxt = node.body[i + 1]
                if isinstance(m, (ast.AnnAssign, ast.Assign)) and isinstance(nxt, ast.Expr) and isinstance(getattr(nxt, 'value', None), ast.Constant) and isinstance(nxt.value.value, str):
                    for f in c['fields']:
                        if f['line'] == m.lineno: f['doc'] = ' '.join(nxt.value.value.split())
            classes[node.name] = c
        elif isinstance(node, (ast.FunctionDef,)) and not node.name.startswith('_'):
            functions[node.name] = {'name': node.name, 'kind': 'function', 'args': arguments(node), 'returns': unparse(node.returns),
                                    'doc': doc_of(node), 'line': node.lineno, 'file': rel, 'owner': None, 'setter': False}
init = (LIB / '__init__.py').read_text()
for m in re.finditer(r'^(\w+) = (\w+)\.(\w+)$', init, re.M):
    exports[m.group(1)] = (m.group(2), m.group(3))

# hand-written descriptions for public members without a docstring
notes, overrides = {}, {}
if NOTES.exists():
    for line in NOTES.read_text().splitlines():
        if line.strip() and not line.startswith('#'):
            key, _, text = line.partition(' | ')
            if key.startswith('='):
                overrides[key[1:].strip()] = text.strip()
            else:
                notes[key.strip()] = text.strip()

# ---------------------------------------------------------------- what robot code can reach
NAME = re.compile(r'\b([A-Z]\w+)\b')
def refs(text):
    return [n for n in NAME.findall(text or '') if n in classes and n not in EXCLUDE]

def all_members(name, seen=None):
    """Members of a class including those inherited from classes in the library."""
    c = classes[name]; out = {}
    for b in c['bases']:
        b = b.split('[')[0].split('.')[-1]
        if b in classes and b != name:
            for k, v in all_members(b).items():
                out[k] = dict(v, inherited=b)
    for k, v in c['members'].items():
        out[k] = dict(v, inherited=None) if k not in out or v['doc'] or True else out[k]
    return out

def public(name):
    out = []
    for k, m in all_members(name).items():
        if (name, k) in EXCLUDE_MEMBERS or k in INTERNAL: continue
        if m['doc'].lstrip().lower().startswith('deprecated'): continue  # kept working for old code, not documented
        if k.startswith('_') and k not in ('__init__', '__getitem__', '__len__', '__iter__', '__contains__'): continue
        out.append(m)
    return out

def doc_anchor(owner, mem):
    """Where a member is documented: on the base class when a subclass shares it."""
    for b in classes.get(owner, {}).get('bases', []):
        b = b.split('[')[0].split('.')[-1]
        if b in reach and any(m['name'] == mem for m in public(b)):
            return doc_anchor(b, mem)
    return f'{owner}.{mem}'

reach, used_by = [], {}
queue = ['Robot'] + [n for n in ('Colour', 'Note', 'GPIOPinMode', 'AnalogPins', 'MotorPower', 'RobotMode', 'RawSerialDevice') if n in classes]
queue += [n for n in classes if n in ('BusServoError', 'BatteryMonitorError', 'BoardDisconnectionError', 'I2CError', 'MetadataKeyError', 'MetadataNotReadyError')]
while queue:
    n = queue.pop(0)
    if n in reach or n in EXCLUDE: continue
    reach.append(n)
    for m in public(n):
        if m['name'] == '__init__' and n != 'Robot': continue
        types = [m['returns']] + [a['type'] for a in m['args']]
        for t in types:
            for r in refs(t):
                if r != n:
                    if t == m['returns'] and m['name'] != '__init__':
                        used_by.setdefault(r, []).append((n, m['name']))
                    queue.append(r)
    for f in classes[n]['fields']:
        for r in refs(f['type']):
            if r != n: used_by.setdefault(r, []).append((n, f['name']))
            queue.append(r)
    for b in classes[n]['bases']:
        b = b.split('[')[0].split('.')[-1]
        if b in classes and b not in EXCLUDE: queue.append(b)

# subclasses of reachable classes: code gets these back where a base class is declared
grew = True
while grew:
    grew = False
    for n, c in classes.items():
        if n in reach or n in EXCLUDE: continue
        if any(b.split('[')[0].split('.')[-1] in reach for b in c['bases']):
            reach.append(n); grew = True
# Where a method is declared to return a base class, the class code actually gets
for cls, owner, member in [('ArduinoStepper', 'Arduino', 'stepper'), ('SoftwareI2CBus', 'Brain', 'i2c_bus')]:
    used_by.setdefault(cls, []).append((owner, member))
ordered = [n for _, ns in GROUPS for n in ns if n in reach]
enums = [n for n in reach if n not in ordered and n == 'Colour' or n not in ordered and any(b.endswith('Enum') or b in ('IntEnum', 'str, Enum', 'Enum') or 'Enum' in b for b in classes[n]['bases'])]
errors = [n for n in reach if n not in ordered and n not in enums and any('Error' in b or 'Exception' in b for b in classes[n]['bases'])]
other = [n for n in reach if n not in ordered + enums + errors]
groups = [(g, [n for n in ns if n in reach]) for g, ns in GROUPS]
groups = [(g, ns) for g, ns in groups if ns]
if other: groups.append(('Other classes', other))
groups.append(('Constants and enums', enums))
groups.append(('Exceptions', errors))

missing = []
def describe(cls, m):
    d = parse_doc(m['doc'])
    okey = f"{cls}.{m['name']}" if cls else m['name']
    if okey in overrides: d['desc'] = [overrides[okey]]
    if not d['desc']:
        key = f"{cls}.{m['name']}" if cls else m['name']
        alt = f"{m.get('inherited')}.{m['name']}" if m.get('inherited') else None
        text = notes.get(key) or (notes.get(alt) if alt else None)
        if text: d['desc'] = [text]
        elif m['name'] not in ('__init__',): missing.append(key)
    return d

# ---------------------------------------------------------------- writing the page
e = lambda s: html.escape(str(s), quote=True)
def prose(text):
    t = e(text)
    t = re.sub(r':(?:class|meth|attr|func|data):`~?([\w.]+)`', lambda m: f'<code>{link(m.group(1))}</code>', t)
    t = re.sub(r'``(.+?)``', r'<code>\1</code>', t)
    return t

def link(name):
    parts = name.split('.')
    if parts[0] in reach:
        return f'<a href="#{name}">{name}</a>'
    return name

def code_type(t):
    t = t.replace('_ServoLookup', 'Mapping[int, BusServo]')
    for x in EXCLUDE:
        t = re.sub(rf'\b{x}\b,\s*|,\s*\b{x}\b', '', t)
    t = re.sub(r'^Union\[(\w+)\]$', r'\1', t)
    t = re.sub(r'(\w+\[str, )Union\[(\w+)\]\]', r'\1\2]', t)
    t = e(t)
    return NAME.sub(lambda m: f'<a href="#{m.group(1)}">{m.group(1)}</a>' if m.group(1) in reach else m.group(1), t)

def sig(prefix, m):
    parts = []
    for a in m['args']:
        if a.get('star'): parts.append('*'); continue
        p = e(a['name'])
        if a['type']: p += ': ' + code_type(a['type'])
        if a['default'] is not None: p += ' = ' + e(a['default'])
        parts.append(p)
    ret = f" &rarr; {code_type(m['returns'])}" if m['returns'] and m['returns'] != 'None' else ''
    return f'{prefix}<b>{e(m["name"])}</b>({", ".join(parts)}){ret}'

nodesc = []
def params_table(m, d, key=''):
    rows = []
    for a in m['args']:
        if a.get('star'): continue
        name = a['name'].lstrip('*')
        if not d['params'].get(name) and notes.get(f'{key}({name})'):
            d['params'][name] = notes[f'{key}({name})']
        if not d['params'].get(name): nodesc.append(f'{key}({name})')
        rows.append(f"<tr><td><code>{e(a['name'])}</code></td><td><code>{code_type(a['type']) or '&ndash;'}</code></td>"
                    f"<td><code>{e(a['default']) if a['default'] is not None else 'required'}</code></td>"
                    f"<td>{'keyword only' if a['kw'] else ''}</td><td>{prose(d['params'].get(name, ''))}</td></tr>")
    if not rows: return ''
    return ('<table class="p"><thead><tr><th>Parameter</th><th>Type</th><th>Default</th><th>Passing</th><th>Description</th></tr></thead><tbody>'
            + ''.join(rows) + '</tbody></table>')

def member_html(cls, m):
    d = describe(cls, m)
    anchor = f'{cls}.{m["name"]}'
    if m['kind'] == 'property':
        access = 'read and write' if m['setter'] else 'read only'
        head = f'<div class="sig"><span class="kw">property</span> <b>{e(m["name"])}</b>: {code_type(m["returns"]) or "&ndash;"} <span class="rw">{access}</span></div>'
    elif m['name'] == '__init__':
        return ''
    elif m['name'] == '__getitem__':
        a = m['args'][0] if m['args'] else {'name': 'key', 'type': ''}
        head = f'<div class="sig"><span class="kw">index</span> <b>[{e(a["name"])}{": " + code_type(a["type"]) if a["type"] else ""}]</b> &rarr; {code_type(m["returns"]) or "&ndash;"}</div>'
    elif m['name'] == '__len__':
        head = f'<div class="sig"><span class="kw">len</span> <b>len(obj)</b> &rarr; int</div>'
    else:
        kw = {'method': 'method', 'classmethod': 'class method', 'staticmethod': 'static method', 'function': 'function'}[m['kind']]
        head = f'<div class="sig"><span class="kw">{kw}</span> {sig("", m)}</div>'
    body = ''.join(f'<p>{prose(p)}</p>' for p in d['desc'])
    if m['kind'] != 'property':
        body += params_table(m, d, f"{m.get('inherited') or cls}.{m['name']}" if cls else m['name'])
    if d['returns']:
        body += f'<p class="f"><span>Returns</span> {prose(d["returns"])}</p>'
    for exc, why in d['raises']:
        body += f'<p class="f"><span>Raises</span> <code>{code_type(exc)}</code> {prose(why)}</p>'
    inh = f'<p class="src">Inherited from <a href="#{m["inherited"]}">{m["inherited"]}</a>.</p>' if m.get('inherited') else ''
    return f'<div class="m" id="{e(anchor)}" data-s="{e((cls or "") + "." + m["name"])}">{head}{body}{inh}</div>'

# How robot code refers to an object of each class, to write "Create with" examples
VAR = {'Robot': 'robot', 'Brain': 'robot.brain', 'Arduino': 'robot.arduino', 'USBServoBoard': 'robot.servo_board',
       'AprilCamera': 'robot.camera', 'BusServoAdapter': 'robot.bus_servo_adapter', 'BrainPins': 'robot.brain.pins',
       'ServoDriver': 'driver', 'I2CBus': 'bus', 'ArduinoI2CBus': 'bus', 'ServoPorts': 'driver.servos', 'Marker': 'marker',
       'Gamepad': 'robot.gamepad'}
EXTRA_WAYS = {'BusServo': [('robot.bus_servo_adapter.servos[1]', 'BusServoAdapter.servos', 'by ID')],
              'Gamepad': [('robot.gamepads[1]', 'Robot.gamepads', 'second player, in the order they connected')],
              'RawSerialDevice': [('Robot(raw_ports=[("1234567890", 115200)])', 'Robot.__init__', 'serial number and baud rate, as a tuple')],
              'ServoPorts': [('robot.servo_board.servos', 'USBServoBoard.servos', '')]}
NOTE = {('Robot', 'arduinos'): 'by serial number or USB port', ('Robot', 'servo_boards'): 'by serial number',
        ('Robot', 'cameras'): 'by serial number or USB port', ('Robot', 'bus_servo_adapters'): 'by serial number, or "gpio"',
        ('Robot', 'raw_serial_devices'): 'by serial number', ('Robot', 'gamepads'): 'first player'}

CODE = {('Arduino', 'pins'): 'robot.arduino.pins[2]', ('AprilCamera', 'see'): 'markers = robot.camera.see()'}
NOTE[('AprilCamera', 'see')] = 'a list of the markers in view: for marker in markers'
for _k in ('arduino', 'servo_board', 'camera', 'bus_servo_adapter'):
    NOTE[('Robot', _k)] = 'when exactly one is connected'
NOTE[('Robot', 'gamepad')] = 'first player'
NOTE[('Arduino', 'pins')] = 'by pin number, or A0 to A5'
EXTRA_WAYS['Stepper'] = [('robot.brain.stepper(step_pin, direction_pin, ...)', 'Brain.stepper', '')]
# Constants and exceptions are used, not created
USE = {
    'Colour': ('Use', ['robot.brain.led.colour = Colour.RED']),
    'Note': ('Use', ['robot.brain.buzzer.buzz(Note.C6, 0.5)']),
    'GPIOPinMode': ('Use', ['robot.arduino.pins[4].mode = OUTPUT', 'robot.brain.pins[17].mode = INPUT_PULLUP']),
    'AnalogPins': ('Use', ['robot.arduino.pins[A0].analog_read()']),
    'MotorPower': ('Use', ['motor.power = BRAKE', 'motor.power = COAST']),
    'RobotMode': ('Use', ['if robot.mode == COMP:']),
}
for _n in ('BusServoError', 'MetadataKeyError', 'MetadataNotReadyError', 'BoardDisconnectionError', 'I2CError', 'BatteryMonitorError'):
    USE[_n] = ('Catch with', [f'except {_n}:'])

ASSIGN = {'DCMotor': 'left_motor', 'Stepper': 'stepper', 'BrainStepper': 'stepper', 'ArduinoStepper': 'stepper',
          'ArduinoServo': 'servo', 'I2CBus': 'bus', 'SoftwareI2CBus': 'bus', 'ArduinoI2CBus': 'bus', 'I2CDevice': 'device',
          'ServoDriver': 'driver', 'BusServo': 'servo', 'Marker': 'markers'}
EXTRA_WAYS['Stepper'] = [('stepper = robot.brain.stepper(step_pin, direction_pin, ...)', 'Brain.stepper', '')]

def ways(n):
    """(code, anchor, note) for each way robot code gets an object of class n."""
    out = []
    if n == 'Robot':
        return [('Robot()', 'Robot.__init__', 'once, at the start of the code')]
    for owner, mem in dict.fromkeys(used_by.get(n, [])):
        if owner == 'ServoPorts' and n == 'DriverServo': pass
        var = VAR.get(owner, owner[0].lower() + owner[1:])
        m = all_members(owner).get(mem)
        note = NOTE.get((owner, mem), '')
        if (owner, mem) in CODE:
            code = CODE[(owner, mem)]
        elif m is None:  # a field of a named tuple
            code = f'{var}.{mem}'
        elif mem == '__getitem__':
            code = f'{var}[{m["args"][0]["name"] if m["args"] else "n"}]'
            if owner == 'BrainPins': code = f'{var}[17]'
        elif m['kind'] == 'property':
            code = f'{var}.{mem}'
            rt = m['returns']
            if rt.startswith('Mapping'): code += '["1234567890"]' if 'camera' not in mem and 'bus_servo' not in mem else ('["usb-1-1.2"]' if 'camera' in mem else '["gpio"]')
            elif rt.startswith('tuple'): code += '[0]'
        else:
            req = [a['name'] for a in m['args'] if a['default'] is None and not a.get('star') and not a['name'].startswith('*')]
            opt = any(a['default'] is not None for a in m['args'])
            code = f'{var}.{mem}(' + ', '.join(req) + (', ...' if opt and req else '') + ')'
            if n in ASSIGN: code = f'{ASSIGN[n]} = {code}'
        out.append((code, doc_anchor(owner, mem), note))
    out += EXTRA_WAYS.get(n, [])
    seen, uniq = set(), []
    for w in out:
        if w[0] not in seen: seen.add(w[0]); uniq.append(w)
    return uniq

def ways_html(n):
    if n in USE:
        label, codes = USE[n]
        return f'<div class="get"><b>{label}</b><ul>' + ''.join(f'<li><code>{e(x)}</code></li>' for x in codes) + '</ul></div>'
    w = ways(n)
    if not w: return ''
    label = 'Create with' if any('(' in c and not c.startswith('Robot(raw') for c, _, _ in w) and n != 'Marker' else 'Get with'
    rows = ''.join(f'<li><code>{e(code)}</code>' + (f' <span class="src">{e(note)}</span>' if note else '')
                   + (f' <a class="opts" href="#{anchor}">arguments</a>' if '(' in code and anchor.split('.')[-1] not in ('__init__',) or anchor == 'Robot.__init__' else '')
                   + '</li>' for code, anchor, note in w)
    return f'<div class="get"><b>{label}</b><ul>{rows}</ul></div>'

def class_html(n):
    c = classes[n]; d = parse_doc(c['doc'])
    if n in overrides: d['desc'] = [overrides[n]]
    if not d['desc'] and notes.get(n): d['desc'] = [notes[n]]
    if not d['desc']: missing.append('class ' + n)
    out = [f'<section class="cls" id="{n}" data-s="{n}"><h3><span class="kw">class</span> {n}</h3>']
    bases = [b for b in c['bases'] if b not in ('object',) and b not in EXCLUDE]
    meta = []
    if bases: meta.append('Bases: ' + ', '.join(f'<code>{code_type(b)}</code>' for b in bases))
    if n in used_by:
        seen = list(dict.fromkeys(doc_anchor(owner, mem) for owner, mem in used_by[n]))
        meta.append('Returned by: ' + ', '.join(f'<a href="#{x}"><code>{x}</code></a>' for x in seen))
    meta.append(f'Source: <code>psc-sr-robot3/{c["file"].split("psc-sr-robot3/")[-1]}</code>, line {c["line"]}')
    out.append(f'<p class="meta">{"<br>".join(meta)}</p>')
    out += [f'<p>{prose(p)}</p>' for p in d['desc']]
    out.append(ways_html(n))
    mem = all_members(n)
    if '__init__' in mem and n not in ('Robot',) and not any(x in n for x in ('Error',)):
        pass
    if n == 'Robot' and '__init__' in mem:
        m = dict(mem['__init__'], name='Robot', kind='function')
        m['args'] = [a for a in m['args'] if a['name'] not in HIDDEN_ARGS]
        dd = parse_doc(c['doc'])
        out.append(f'<div class="m" id="Robot.__init__"><div class="sig"><span class="kw">constructor</span> {sig("", m)}</div>{params_table(m, dd, 'Robot')}</div>')
    fields = [f for f in c['fields'] if not f['name'].startswith('_') and f['name'] not in ('model_config',)]
    if fields and not any(f['name'] == 'Config' for f in fields):
        kind = 'Members' if n in enums else 'Fields'
        rows = ''.join(f"<tr id=\"{n}.{e(f['name'])}\"><td><code>{e(f['name'])}</code></td><td><code>{code_type(f['type']) or '&ndash;'}</code></td><td><code>{e(f['value']) if f['value'] is not None else ''}</code></td><td>{prose(f.get('doc', ''))}</td></tr>" for f in fields)
        out.append(f'<table class="p"><thead><tr><th>{kind[:-1]}</th><th>Type</th><th>Value</th><th>Description</th></tr></thead><tbody>{rows}</tbody></table>')
    ms = [m for m in public(n) if m['name'] != '__init__']
    parents = [b.split('[')[0].split('.')[-1] for b in c['bases']]
    parents = [b for b in parents if b in reach]
    if parents:
        shared = {m['name'] for b in parents for m in public(b)}
        ms = [m for m in ms if m['name'] not in shared]
        out.append('<p>' + ' '.join(f'Has every property and method of <a href="#{b}"><code>{b}</code></a>, documented there.' for b in parents)
                   + (' It also has:' if ms else '') + '</p>')
    props = [m for m in ms if m['kind'] == 'property']
    meths = [m for m in ms if m['kind'] != 'property']
    if props: out.append('<h4>Properties</h4>' + ''.join(member_html(n, m) for m in props))
    if meths: out.append('<h4>Methods</h4>' + ''.join(member_html(n, m) for m in meths))
    out.append('</section>')
    return '\n'.join(out)

head = subprocess.run(['git', '-C', str(REPO), 'describe', '--tags', '--always'], capture_output=True, text=True).stdout.strip()
version = re.search(r'PSC_SR_VERSION="?([\w.]+)', (REPO / 'files/python/install-packages.sh').read_text())
version = version.group(1) if version else ''

exp_rows = []
for name, (cls, member) in exports.items():
    if name in EXCLUDE_EXPORTS or cls not in reach: continue
    val = next((f['value'] for f in classes[cls]['fields'] if f['name'] == member), '')
    exp_rows.append(f'<tr><td><code>{name}</code></td><td><code><a href="#{cls}">{cls}</a>.{member}</code></td><td><code>{e(val)}</code></td></tr>')

obj_rows = []
for g, ns in groups:
    for n in ns:
        if n in USE or n in ('Stepper', 'I2CBus'): continue  # covered by their subclasses
        for code, anchor, note in ways(n):
            args_link = f' <a class="opts" href="#{anchor}">arguments</a>' if '(' in code else ''
            obj_rows.append(f'<tr><td><a href="#{n}"><code>{n}</code></a></td><td><code>{e(code)}</code>{args_link}</td><td>{e(note)}</td></tr>')
objects_table = ('<table class="p"><thead><tr><th>Class</th><th>Code</th><th>Notes</th></tr></thead><tbody>'
                 + ''.join(obj_rows) + '</tbody></table>')
sections, nav = [], []
for g, ns in groups:
    gid = re.sub(r'\W+', '-', g.lower()).strip('-')
    sections.append(f'<h2 id="{gid}">{e(g)}</h2>' + ''.join(class_html(n) for n in ns))
    nav.append(f'<li><a href="#{gid}">{e(g)}</a><ul>' + ''.join(f'<li><a href="#{n}">{n}</a></li>' for n in ns) + '</ul></li>')
fn_html = ''.join(member_html(None, dict(functions[f], inherited=None)).replace('id="None.', 'id="') for f in ('list_ports',) if f in functions)

css = (Path(__file__).with_name('style.css')).read_text()
page = f'''<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<base target="_self">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>sr.robot3 API reference | PSC Robotics</title>
<meta name="description" content="Technical reference for every class, property and method in the PSC Robotics sr.robot3 library.">
<style>{css}</style>
</head>
<body>
<header><div><h1>sr.robot3 API reference</h1><p>psc-sr-robot3 {e(version)}, PSC Robotics OS {e(head.split('-')[0])}. Generated from the library source.</p></div>
<div class="tools"><input id="q" type="search" placeholder="Filter, e.g. stepper or position" aria-label="Filter the reference"><a id="full" href="./" target="_blank" rel="noopener">Open full page</a></div></header>
<div class="wrap">
<nav aria-label="Contents"><ul><li><a href="#conventions">Conventions</a></li><li><a href="#objects">Getting each object</a></li><li><a href="#exports">Module exports</a></li>{''.join(nav)}<li><a href="#functions">Functions</a></li></ul></nav>
<main>
<h2 id="conventions">Conventions</h2>
<p>All names are imported from <code>sr.robot3</code>. <code>robot</code> is the object returned by <code>Robot()</code>. Pin numbers on the brain board are BCM GPIO numbers. Distances are in millimetres, angles in radians, times in seconds and pulse widths in microseconds unless a description says otherwise.</p>
<p>A property marked <i>read and write</i> can be assigned; <i>read only</i> raises <code>AttributeError</code> when assigned. Parameters marked <i>keyword only</i> must be passed by name. Where a class is reached through a mapping, such as <code>robot.arduinos</code>, the key is the board's serial number. An Arduino or camera without its own serial number uses its USB port instead, such as <code>usb-1-1.2</code>.</p>
<p>For worked examples see the <a href="https://docs.psc-robotics.uk/doc/programming-Q3g70AUFay">Programming</a> pages of the PSC Robotics docs.</p>
<h2 id="objects">Getting each object</h2>
<p>Robot code never calls these classes' constructors. Each object is created or fetched through <code>robot</code>, as below, and can be stored in a variable with any name, such as <code>left_motor</code> and <code>right_motor</code>. Calling a method that creates an object again with the same pins returns the same object. Follow <i>arguments</i> for every argument the method takes.</p>
{objects_table}
<h2 id="exports">Module exports</h2>
<p>Classes: <code>Robot</code>, <code>Colour</code>, <code>Note</code>, <code>RawSerialDevice</code>; functions: <code>list_ports</code>; exceptions: see <a href="#exceptions">Exceptions</a>. Constants:</p>
<table class="p"><thead><tr><th>Name</th><th>Same as</th><th>Value</th></tr></thead><tbody>{''.join(exp_rows)}</tbody></table>
{''.join(sections)}
<h2 id="functions">Functions</h2>
{fn_html}
</main></div>
<script>
{{
// Inside another page's frame (such as the docs): compact layout, and anchors open in place
if (window.self !== window.top) document.documentElement.classList.add('embedded');
const q = document.getElementById('q');
q.addEventListener('input', () => {{
  const t = q.value.trim().toLowerCase();
  for (const s of document.querySelectorAll('section.cls')) {{
    let any = false;
    for (const m of s.querySelectorAll('.m')) {{ const hit = !t || m.textContent.toLowerCase().includes(t) || s.id.toLowerCase().includes(t); m.hidden = !hit; any ||= hit; }}
    s.hidden = !(any || !t || s.id.toLowerCase().includes(t) || s.querySelector('p')?.textContent.toLowerCase().includes(t));
  }}
}});
}}
</script>
</body>
</html>
'''
OUT.parent.mkdir(parents=True, exist_ok=True)
OUT.write_text(page)
n_members = sum(len(public(n)) for n in reach)
print(f'{len(reach)} classes, {n_members} members -> {OUT.relative_to(REPO)} ({len(page)//1024} KB)')
print('reached:', ', '.join(reach))
if nodesc:
    print(f'{len(nodesc)} parameters with no description: ' + ', '.join(nodesc))
if missing:
    print(f'{len(missing)} public members with no description:')
    for k in missing: print('  ' + k)
