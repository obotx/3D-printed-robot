"""Runs the real control code against the simulated motors. Start with:  python3 -m unittest -v"""
import math
import os
import random
import struct
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from rackbot import robstride as rs
from rackbot.config import *
from rackbot.kinematics import Pose, problem, to_joints, to_pose
from rackbot.robot import AXES, Robot, RobotError
from rackbot.sim import FakeClock, SimBus


def ready(**kw):
    clock = FakeClock()
    bus = SimBus(clock, **kw)
    r = Robot(bus, clock, memory=None, log=lambda t: None)
    r.connect(); r.home()
    return r, bus


class Protocol(unittest.TestCase):
    def test_manual_example(self):
        """Example from chapter 4.1.16 of the manual: read loc_kp of motor 0x7F with host 0xFD."""
        self.assertEqual(rs.frame_id(17, 0xFD, 0x7F), 0x1100FD7F)
        self.assertEqual(struct.pack('<HHI', 0x701E, 0, 0).hex(), '1e70000000000000')
        self.assertEqual(struct.unpack('<f', bytes.fromhex('0000f041'))[0], 30.0)

    def test_second_manual_example(self):
        """Chapter 3.3.5: the frame 90 07 e8 0c is message type 18 from host 0xFD to motor 1."""
        self.assertEqual(0x9007E80C >> 3, rs.frame_id(18, 0xFD, 1))

    def test_round_trip(self):
        for x in (-12.5, -1.0, 0.0, 3.3, 12.5):
            self.assertAlmostEqual(rs.from_u16(rs.to_u16(x, rs.P_RANGE), rs.P_RANGE), x, delta=4e-4)

    def test_turn_counting(self):
        """The feedback angle wraps every 4 turns; the driver has to keep counting."""
        clock = FakeClock(); bus = SimBus(clock); m = rs.MotorBus(bus, [4], clock=clock.time)
        m.read(4, 'mech_pos', clock.sleep)
        sim = bus.m[4]; start = sim.pos
        for k in range(200):
            sim.pos = start + k * 0.4
            m.write(4, 'limit_spd', 1.0); m.poll()
        self.assertAlmostEqual(m.state[4].pos, sim.pos - sim.zero, delta=0.01)


class Geometry(unittest.TestCase):
    def test_there_and_back(self):
        random.seed(1)
        for _ in range(500):
            p = Pose(random.uniform(100, 1200), random.uniform(200, 490), random.uniform(-45, 45), random.uniform(-160, 160), 10)
            q = to_pose(to_joints(p))
            for k in ('height', 'reach', 'tilt'):
                self.assertAlmostEqual(getattr(p, k), getattr(q, k), places=6)

    def test_limits(self):
        self.assertIsNone(problem(Pose(600, 400)))
        self.assertIsNone(problem(Pose(900, 490)))
        self.assertIn('reach', problem(Pose(600, 495)))
        self.assertIn('lower stop', problem(Pose(300, 400)))
        self.assertIn('tilt', problem(Pose(600, 400, 46)))
        self.assertIsNotNone(problem(Pose(1200, 400, 0)))


class Motion(unittest.TestCase):
    def test_homing_finds_true_position(self):
        r, bus = ready()
        for n in ('z1', 'z2', 'x', 'grip'):
            self.assertAlmostEqual(r.axis(n), bus.axis(n), delta=1.3, msg=n)
        self.assertEqual(r.state, 'ready')

    def test_homing_from_uneven_carriages(self):
        r, bus = ready(z1=330.0, z2=300.0)
        self.assertAlmostEqual(bus.axis('z1'), bus.axis('z2'), delta=1.0)

    def test_homing_can_be_interrupted(self):
        clock = FakeClock(); bus = SimBus(clock)
        r = Robot(bus, clock, memory=None, log=lambda t: None); r.connect()
        t_end = [clock.t + 3.0]; sleep = clock.sleep
        def spy(dt):
            sleep(dt)
            if clock.t > t_end[0]:
                t_end[0] = 1e9; r.stop()
        clock.sleep = spy
        with self.assertRaises(RobotError) as e:
            r.home()
        self.assertIn('user', str(e.exception)); self.assertEqual(r.state, 'connected')

    def test_homing_refuses_when_arm_is_up(self):
        clock = FakeClock(); bus = SimBus(clock, z1=600.0, z2=600.0)
        r = Robot(bus, clock, memory=None, log=lambda t: None); r.connect()
        with self.assertRaises(RobotError):
            r.home()

    def test_moves_reach_the_target_with_load(self):
        r, bus = ready(payload=0.5)
        for goal in (dict(height=800, reach=490), dict(tilt=30, height=900, reach=400), dict(yaw=120), dict(tilt=-30, height=500), dict(tilt=0, yaw=-90, height=400, reach=300, grip=25)):
            self.assertIsNone(r.goto(**goal), goal)
            self.assertTrue(r.wait(90), (goal, r.info()))
            r.run(0.5)
            true = to_pose({n: bus.axis(n) for n in AXES})
            self.assertAlmostEqual(true.height, r.target.height, delta=3.0)
            self.assertAlmostEqual(true.reach, r.target.reach, delta=2.0)
            self.assertAlmostEqual(true.tilt, r.target.tilt, delta=0.4)
            self.assertAlmostEqual(true.yaw, r.target.yaw, delta=0.3)

    def test_never_leaves_the_allowed_range(self):
        r, bus = ready(); random.seed(3); done = 0
        for _ in range(25):
            g = dict(height=random.uniform(50, 1250), reach=random.uniform(200, 490), tilt=random.uniform(-45, 45), yaw=random.uniform(-160, 160), grip=random.uniform(0, 30))
            if r.goto(**g):
                continue
            for _ in range(600):
                r.tick(0.02); r.clock.sleep(0.02)
                self.assertIsNone(problem(r.cur), vars(r.cur))
                self.assertEqual(r.state, 'ready', r.message)
                if not r.busy():
                    done += 1; break
        self.assertGreater(done, 3)

    def test_parks_from_every_position(self):
        r, bus = ready(); n = 0; random.seed(5)
        for start in (dict(height=170, reach=410, tilt=-31, yaw=60), dict(height=900, reach=330, tilt=43, yaw=-150)):
            self.assertIsNone(r.goto(**start), start); self.assertTrue(r.wait(90), (start, r.info()))
            self.assertIsNone(r.park()); self.assertTrue(r.wait(90), (start, r.info())); r.run(0.5)
            self.assertAlmostEqual(bus.axis('z1'), Z_MIN + 1, delta=1.5); self.assertAlmostEqual(bus.axis('z2'), Z_MIN + 1, delta=1.5)
        while n < 100:                                             # the command is accepted wherever the arm is
            p = Pose(random.uniform(150, 1135), random.uniform(207, 490), random.uniform(-45, 45), random.uniform(-160, 160), random.uniform(0, 30))
            if problem(p) is None:
                r.cur, r.target = p, Pose(**vars(p)); self.assertIsNone(r.park(), vars(p)); n += 1

    def test_planner_never_gets_stuck(self):
        r, _ = ready(); random.seed(5); n = 0
        def pick():
            while True:
                p = Pose(random.uniform(150, 1135), random.uniform(207, 490), random.uniform(-45, 45), random.uniform(-160, 160), random.uniform(0, 30))
                if problem(p) is None:
                    return p
        while n < 60:
            a, b = pick(), pick(); n += 1
            r.cur, r.target, r.vel = a, Pose(**vars(a)), dict.fromkeys(r.vel, 0.0)
            self.assertIsNone(r.goto(**vars(b)))
            for _ in range(1500):
                r._plan(0.02)
                if not r.busy():
                    break
            self.assertFalse(r.busy(), (vars(a), vars(b)))

    def test_bad_target_is_refused(self):
        r, _ = ready()
        self.assertIn('reach', r.goto(reach=550)); self.assertIn('reach', r.goto(reach=200))
        self.assertIsNotNone(r.goto(height=100))
        self.assertFalse(r.busy())

    def test_soft_stop(self):
        r, _ = ready(); r.goto(height=800); r.run(1.0)
        h = r.cur.height; r.stop(); r.run(1.0)
        self.assertFalse(r.busy()); self.assertLess(r.cur.height - h, 40)


class Driving(unittest.TestCase):
    def test_straight_and_turn(self):
        r, bus = ready()
        for _ in range(50):
            r.drive(200, 0); r.run(0.1)
        r.run(1.5)
        self.assertAlmostEqual(bus.px, 1000, delta=80); self.assertAlmostEqual(bus.py, 0, delta=5)
        for _ in range(30):
            r.drive(0, 30); r.run(0.1)
        r.run(1.5)
        self.assertAlmostEqual(math.degrees(bus.heading), 90, delta=12)
        h = bus.heading                                            # the middle of the drive axle stays where it is
        self.assertAlmostEqual(bus.px + AXLE_X * math.cos(h), 1000 + AXLE_X, delta=80); self.assertAlmostEqual(bus.py + AXLE_X * math.sin(h), 0, delta=5)

    def test_command_expires(self):
        r, bus = ready(); r.drive(200, 0); r.run(3.0)
        self.assertAlmostEqual(bus.by['wheel_l'].vel, 0, delta=0.05)

    def test_wheels_stop_when_the_program_dies(self):
        r, bus = ready()
        for _ in range(10):
            r.drive(200, 0); r.run(0.1)
        self.assertGreater(abs(bus.by['wheel_l'].vel), 3)
        r.clock.sleep(1.0); bus.recv(0); z = bus.axis('z2')
        self.assertFalse(bus.by['wheel_l'].on)
        r.clock.sleep(1.0); bus.recv(0)
        self.assertTrue(bus.by['z2'].on); self.assertAlmostEqual(bus.axis('z2'), z, delta=0.2)


class Safety(unittest.TestCase):
    def test_emergency_stop(self):
        r, bus = ready(payload=0.5); r.goto(height=800, reach=490); r.wait(60)
        bus.set_power(False); h0 = bus.axis('z2'); r.run(1.0)
        self.assertEqual(r.state, 'fault'); self.assertIn('stop button', r.message)
        self.assertGreater(h0 - bus.axis('z2'), 5)            # the arm sinks slowly, it does not drop
        self.assertLess(h0 - bus.axis('z2'), 150)
        bus.set_power(True); r.run(0.2)
        self.assertIn('home again', r.clear()); self.assertEqual(r.state, 'off')

    def test_blocked_axis(self):
        r, bus = ready(); bus.STOPS = {**bus.STOPS, 'x': (S_STOP, 250.0)}
        r.goto(reach=480); r.run(8.0)
        self.assertEqual(r.state, 'fault'); self.assertIn('x is blocked', r.message)

    def test_hot_motor(self):
        r, bus = ready(); bus.by['z2'].temp = 80.0; r.run(0.2)
        self.assertEqual(r.state, 'fault'); self.assertIn('too hot', r.message)

    def test_parked_arm_stays_level_without_power(self):
        """In the parking position both carriages sink onto their bumpers, empty and with 500 g."""
        for payload in (0.0, 0.5):
            r, bus = ready(payload=payload)
            self.assertIsNone(r.goto(height=700, reach=450, tilt=10)); self.assertTrue(r.wait(60))
            self.assertIsNone(r.park()); self.assertTrue(r.wait(60))
            r.shutdown(); bus.set_power(False)
            for _ in range(10):
                bus.clock.sleep(1.0); bus.recv(0.0)
            for n in ('z1', 'z2'):
                self.assertAlmostEqual(bus.axis(n), Z_STOP, delta=3.0, msg=f'{n} with {payload} kg')

    def test_missing_motor(self):
        clock = FakeClock(); bus = SimBus(clock); bus.silent.add(5)
        with self.assertRaises(RobotError) as e:
            Robot(bus, clock, memory=None, log=lambda t: None).connect()
        self.assertIn('z2', str(e.exception))

    def test_yaw_is_remembered(self):
        with tempfile.TemporaryDirectory() as d:
            clock = FakeClock(); bus = SimBus(clock); f = os.path.join(d, 'yaw.json')
            r = Robot(bus, clock, memory=f, log=lambda t: None); r.connect(); r.home()
            r.goto(yaw=100); r.wait(60); r.park(); r.wait(60); r.goto(yaw=70); r.wait(60); r.shutdown()
            clock.sleep(3.0); bus.set_power(False); clock.sleep(5.0); bus.set_power(True)
            r2 = Robot(bus, clock, memory=f, log=lambda t: None); r2.connect(); r2.home(yaw_is_forward=False)
            self.assertAlmostEqual(r2.axis('yaw'), bus.axis('yaw'), delta=0.5)


if __name__ == '__main__':
    unittest.main()
