import os
import sys
import time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from rackbot import robstride as rs
from rackbot.config import *


def open_bus(ids):
    if '--sim' in sys.argv:
        from rackbot.sim import SimBus
        bus = SimBus()
    else:
        bus = rs.SocketCan(CAN_CHANNEL)
    return rs.MotorBus(bus, ids, HOST_ID)


def scan(m, ids=range(1, 128)):
    """Returns the ids of all motors that answer."""
    found = []
    for i in ids:
        m.ping(i)
        time.sleep(0.004)
        m.poll()
    time.sleep(0.05); m.poll()
    for (i, name) in list(m.params):
        if name == 'id':
            found.append(i)
    return sorted(found)
