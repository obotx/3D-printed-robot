#!/usr/bin/env python3
"""Gives a motor its number. Connect ONE motor only, then for example:  python3 tools/set_id.py z2
Names and numbers are in rackbot/config.py. New motors usually come with number 127; any number is found."""
from _common import *

if len(sys.argv) < 2 or sys.argv[1] not in MOTORS:
    sys.exit(__doc__ + '\nNames: ' + ', '.join(MOTORS))
name = sys.argv[1]; new = MOTORS[name]['id']
m = open_bus([])
ids = scan(m)
if len(ids) != 1:
    sys.exit(f'Expected one motor, found {ids or "none"}. Connect only the motor that gets the new number.')
m.set_id(ids[0], new); time.sleep(0.2); m.params.clear()
ids = scan(m)
print(f'Done: the motor is now {new} ({name}). Label it.' if ids == [new] else f'Failed, the bus now shows {ids}.')
