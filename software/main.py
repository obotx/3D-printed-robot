#!/usr/bin/env python3
"""Starts the robot control and its web page.

  python3 main.py            real robot on can0
  python3 main.py --sim      simulated robot, no hardware needed
"""
import argparse
import signal
import sys
import time
from rackbot.config import CAN_CHANNEL
from rackbot.robot import Robot
from rackbot.web import serve

a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
a.add_argument('--sim', action='store_true'); a.add_argument('--can', default=CAN_CHANNEL); a.add_argument('--port', type=int, default=8080)
a = a.parse_args()

if a.sim:
    from rackbot.sim import SimBus
    bus = SimBus()
else:
    from rackbot.robstride import SocketCan
    try:
        bus = SocketCan(a.can)
    except OSError as e:
        sys.exit(f'{a.can} is not available ({e}). Run setup_pi.sh and restart the Pi.')
robot = Robot(bus, memory=None if a.sim else '~/.rackbot_yaw.json')
robot.start()
srv = serve(robot, a.port, 'simulation' if a.sim else a.can)
signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
print(f'Control page: http://localhost:{a.port}')
try:
    srv.serve_forever()
except (KeyboardInterrupt, SystemExit):
    pass
finally:
    robot.drive_cmd = (0.0, 0.0)
    if robot.state == 'ready':
        robot.stop(); time.sleep(0.5)
    print('Program ended. The arm motors keep holding; use "Motors off" on the page to release them.')
    bus.close()
