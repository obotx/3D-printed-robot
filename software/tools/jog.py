#!/usr/bin/env python3
"""Turns one motor slowly by a small angle, to check the direction before the first homing:

  python3 tools/jog.py z2          moves 10 mm (or 5 degrees) in the positive direction
  python3 tools/jog.py z2 -10      the other way

If the axis moves the wrong way, change its sign in rackbot/config.py."""
from _common import *

MEANING = {'yaw': 'column turns left (seen from above)', 'wheel_l': 'left wheel drives forward', 'wheel_r': 'right wheel drives forward',
           'z1': 'rear carriage goes up', 'z2': 'front carriage goes up', 'x': 'arm extends', 'grip': 'gripper opens'}
args = [a for a in sys.argv[1:] if a != '--sim']
if not args or args[0] not in MOTORS:
    sys.exit(__doc__ + '\nNames: ' + ', '.join(MOTORS))
name = args[0]; cfg = MOTORS[name]; i = cfg['id']
step = float(args[1]) if len(args) > 1 else (5.0 if name == 'yaw' else 10.0)
m = open_bus([i])
pos = m.read(i, 'mech_pos')
if pos is None:
    sys.exit(f'Motor {i} ({name}) does not answer.')
print(f'{name}: moving {step:+g}. Expected for +: {MEANING[name]}')
m.stop(i, clear_fault=True); m.write(i, 'run_mode', rs.MODE_POSITION); m.write(i, 'limit_torque', min(1.0, cfg['torque']))
m.write(i, 'can_timeout', 0); m.write(i, 'limit_spd', 1.0); m.write(i, 'loc_ref', pos); m.enable(i); m.write(i, 'loc_ref', pos)
goal = pos + cfg['sign'] * SCALE[name] * step
try:
    for k in range(101):
        m.write(i, 'loc_ref', pos + (goal - pos) * k / 100); time.sleep(0.02); m.poll()
    time.sleep(0.3); m.poll()
    print(f'moved {(m.state[i].pos - pos) / (cfg["sign"] * SCALE[name]):+.1f}, torque {m.state[i].torque:+.2f} N m')
    if name not in ('z1', 'z2', 'x'):
        raise KeyboardInterrupt
    input('The motor holds the axis. Press Enter to release it (the arm can sink).')
except (KeyboardInterrupt, EOFError):
    pass
finally:
    m.stop(i)
