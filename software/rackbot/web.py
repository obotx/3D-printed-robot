"""Small control page. Open http://<name of the Pi>.local:8080 on a phone or PC in the same network."""
import json
import os
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from .config import *
from .robot import RobotError

PAGE = os.path.join(os.path.dirname(__file__), 'page.html')


def serve(robot, port=8080, bus_name=''):
    limits = dict(height=[H_MIN, H_MAX], reach=[REACH_MIN + 3, REACH_MAX], tilt=[-TILT_MAX, TILT_MAX], yaw=[-YAW_MAX, YAW_MAX],
                  grip=[0, GRIP_OPEN], drive=DRIVE_MAX, turn=TURN_MAX, bus=bus_name)

    def command(c):
        k = c.get('cmd')
        if k == 'goto':
            return robot.goto(**{a: float(c[a]) for a in ('height', 'reach', 'tilt', 'yaw', 'grip') if a in c})
        if k == 'drive':
            return robot.drive(float(c.get('v', 0)), float(c.get('w', 0)))
        if k == 'stop':
            return robot.stop()
        if k == 'park':
            return robot.park()
        if k == 'clear':
            return robot.clear()
        if k == 'off':
            return background(robot.shutdown_keep_running)
        if k == 'home':
            def job():
                if robot.state in ('off', 'fault'):
                    robot.connect()
                robot.home(yaw_is_forward=bool(c.get('forward', True)))
            return background(job)
        return 'unknown command'

    def background(job):
        if robot.state == 'homing':
            return 'homing is running'

        def run():
            try:
                job()
            except (RobotError, OSError) as e:
                robot.say(str(e))
        threading.Thread(target=run, daemon=True).start()

    class Handler(BaseHTTPRequestHandler):
        def _out(self, body, kind='application/json', code=200):
            self.send_response(code)
            self.send_header('Content-Type', kind); self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store'); self.end_headers(); self.wfile.write(body)

        def do_GET(self):
            if self.path == '/':
                with open(PAGE, 'rb') as f:
                    self._out(f.read(), 'text/html; charset=utf-8')
            elif self.path == '/state':
                self._out(json.dumps({**robot.info(), 'limits': limits}).encode())
            else:
                self._out(b'{}', code=404)

        def do_POST(self):
            # only same-site JSON requests: keeps other web pages from driving the robot
            if self.path != '/cmd' or 'application/json' not in self.headers.get('Content-Type', ''):
                return self._out(b'{}', code=404)
            try:
                c = json.loads(self.rfile.read(min(4096, int(self.headers.get('Content-Length', 0)))))
                why = command(c)
            except (ValueError, TypeError, AttributeError) as e:
                why = f'bad command: {e}'
            self._out(json.dumps({'error': why}).encode())

        def log_message(self, *a):
            pass

    srv = ThreadingHTTPServer(('0.0.0.0', port), Handler)
    srv.daemon_threads = True
    return srv
