#!/usr/bin/env python3
"""Lists every motor that answers on the CAN bus."""
from _common import *

m = open_bus([])
ids = scan(m)
names = {c['id']: n for n, c in MOTORS.items()}
print('Motors found:', ', '.join(f'{i} ({names.get(i, "not used by this robot")})' for i in ids) or 'none. Check supply, cable and the 120 ohm resistors.')
missing = [f'{i} ({n})' for i, n in names.items() if i not in ids]
if ids and missing:
    print('Missing:', ', '.join(missing))
