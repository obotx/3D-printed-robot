# 7. Software

The control program runs on the Raspberry Pi and talks to all seven motors over one CAN line. It is plain Python 3 and needs one extra package, python-can.

| File | Purpose |
| --- | --- |
| [main.py](../software/main.py) | Starts the control and its web page |
| [rackbot/config.py](../software/rackbot/config.py) | Geometry, motor numbers, directions, limits and speeds |
| [rackbot/kinematics.py](../software/rackbot/kinematics.py) | Converts positions and refuses those in which the arm would touch something |
| [rackbot/robot.py](../software/rackbot/robot.py) | Homing, motion, driving and supervision |
| [rackbot/robstride.py](../software/rackbot/robstride.py) | Motor driver, written from the EduLite 05 manual |
| [rackbot/sim.py](../software/rackbot/sim.py) | Simulated motors that answer the same CAN messages as the real ones |
| [rackbot/web.py](../software/rackbot/web.py), [page.html](../software/rackbot/page.html) | Control page for phone and PC |
| [tools](../software/tools) | Number, find and test the motors |
| [tests](../software/tests) | 25 tests with simulated motors |
| [setup_pi.sh](../software/setup_pi.sh) | Prepares the Raspberry Pi |

## Try it without a robot

On any PC with Python 3:

```bash
cd software
python3 main.py --sim
```

Then open `http://localhost:8080` and press Home. The tests run with `python3 -m unittest discover -s tests`.

## Control page

![The control page with sliders for the arm, buttons for driving and a table of motor torque and temperature](images/control-page.png)

| Button | What it does |
| --- | --- |
| Stop | Brakes and holds all axes. It does not replace the red stop button on the robot |
| Home | Switches the motors on and finds the zero points by touching the end stops |
| Park | Moves to the lowest position with the arm in balance |
| Clear fault | Continues after a fault, once its cause is removed |
| Motors off | Takes the power off the motors. The arm sinks, so press Park first |

Move a slider and let go: the robot drives there with limited speed and acceleration. Hold a drive button to drive.

## Your own programs

Stop the control page first; only one program may talk to the motors. Save this in the software folder:

```python
from rackbot.robot import Robot
from rackbot.robstride import SocketCan

robot = Robot(SocketCan('can0'))
robot.connect()
robot.home()
robot.start()
robot.goto(height=700, reach=450)   # mm
robot.wait()
robot.goto(yaw=90, tilt=15)         # degrees
robot.wait()
robot.goto(grip=20)                 # mm per finger
robot.wait()
robot.park()
robot.wait()
robot.shutdown()
```

| Command | Effect |
| --- | --- |
| `connect()` | Checks every motor, sets its limits and switches it on where it stands |
| `home()` | Finds the zero points. First empty the gripper, push both carriages down and point the arm straight forward |
| `start()` | Runs the control loop in the background |
| `goto(height, reach, tilt, yaw, grip)` | Sets a new target. Give only the values that change. Returns `None`, or the reason if the target is refused |
| `wait(timeout=60)` | Waits until the target is reached. Returns `True` if it is |
| `drive(v, w)` | Drives with `v` mm/s and turns left with `w` degrees per second. It ends after 0.4 s, so repeat it to keep driving |
| `stop()` | Brakes and holds all axes |
| `clear()` | Leaves the fault state. Returns the reason if that is not possible |
| `park()` | Moves to the lowest position with the arm in balance |
| `shutdown()` | Switches the motors off |
| `info()` | State, target, measured position, torque and temperature of every motor |

| Value | Range | Top speed |
| --- | --- | --- |
| `height` of the finger centre | 305 to 910 mm with a level arm, 155 to 1135 mm tilted | 120 mm/s |
| `reach` from the column axis | 207 to 490 mm | 200 mm/s |
| `tilt` | −45 to 45° | 12°/s |
| `yaw`, column rotation, + is left | −160 to 160° | 40°/s |
| `grip`, opening per finger | 0 to 30 mm | 60 mm/s |
| `v`, driving | −300 to 300 mm/s | |
| `w`, turning, + is left | −45 to 45°/s | |

## What the program watches

The control loop runs 50 times per second. It stops the wheels and holds the arm as soon as

- a motor does not answer for 0.4 s, for example because the stop button is pressed,
- a motor reports a fault or switches itself off,
- a motor gets hotter than 75 °C,
- an axis lags more than 8 mm (column: 4°) behind its target for 0.3 s, because something blocks it.

The wheels stop by themselves when no command arrives for 0.3 s. The arm motors keep holding if the Raspberry Pi fails. With less than 21 V the program refuses to start. After the stop button was pressed, the motors have lost their turn count, so the robot must be homed again.

## Motors

| Name | Number | + direction | Torque limit |
| --- | --- | --- | --- |
| `yaw` | 1 | Column turns left, seen from above | 1.2 N·m |
| `wheel_l` | 2 | Robot drives forward | 2.5 N·m |
| `wheel_r` | 3 | Robot drives forward | 2.5 N·m |
| `z1` | 4 | Rear carriage goes up | 1.6 N·m |
| `z2` | 5 | Front carriage goes up | 1.6 N·m |
| `x` | 6 | Arm extends | 0.9 N·m |
| `grip` | 7 | Gripper opens | 0.45 N·m |

## Simulation in the browser

[![The simulation in the browser: the robot grips a can from a stand](images/simulation.png)](https://obotx.github.io/3D-printed-robot/simulation.html)

The [simulation](https://obotx.github.io/3D-printed-robot/simulation.html) is the same control program in JavaScript, with the same limits, speeds, homing steps and torque settings. Motors, weight, friction, end stops and the braking of the falling arm are calculated 1,000 times per second.

You can

- start the pick and place demo: the robot carries a 500 g can from one stand to the other,
- move every axis and drive with the buttons or the keys W, A, S, D,
- put 200 g or 500 g into the gripper and watch the motor torque,
- press the red stop button and see how the arm sinks.

It leaves out bending, play in the gears, tipping and wheel slip.

---

Previous: [First start](06-first-start.md) | [All chapters](README.md) | Next: [Safety and open points](08-safety.md)
