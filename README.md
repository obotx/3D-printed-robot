# Rack robot: a 100 cm tall 3D-printed robot

[![Release 1.0](https://img.shields.io/badge/release-1.0-1d4172)](https://github.com/obotx/3D-printed-robot/releases)
[![Try the simulation](https://img.shields.io/badge/try_it-simulation-f08c22)](https://obotx.github.io/3D-printed-robot/simulation.html)
[![Open the 3D model](https://img.shields.io/badge/open-3D_model-f08c22)](https://obotx.github.io/3D-printed-robot/3d-model.html)
[![Licence CC BY-NC-SA 4.0](https://img.shields.io/badge/licence-CC_BY--NC--SA_4.0-555)](LICENSE)

![The robot in three positions: arm tilted up, arm level, column turned and arm tilted down](docs/images/hero.jpg)

A driving robot with a rotating column, two vertical axes and a tilting arm. All three linear axes are printed racks with pinions. Seven brushless motors and a Raspberry Pi move it, and all 141 printed parts fit a normal 3D printer.

**You can try it right now, without printing anything:**

| [Drive it in the simulation](https://obotx.github.io/3D-printed-robot/simulation.html) | [Turn the 3D model](https://obotx.github.io/3D-printed-robot/3d-model.html) |
| :---: | :---: |
| [![Moving picture of the simulation: the robot takes a can from one stand and puts it on the other](docs/images/simulation.gif)](https://obotx.github.io/3D-printed-robot/simulation.html) | [![The 3D model page with sliders for every axis](docs/images/3d-model.png)](https://obotx.github.io/3D-printed-robot/3d-model.html) |
| Start the pick and place demo, drive with W, A, S, D, or press the stop button | Move every axis, open the base, click a part for its print settings |
| [![The simulation page with the demo running, sliders for the arm, buttons for driving and the torque chart of the motors](docs/images/simulation.png)](https://obotx.github.io/3D-printed-robot/simulation.html) | [![The 3D model page with the open base, the selected part in yellow and its print settings](docs/images/3d-model-inside.png)](https://obotx.github.io/3D-printed-robot/3d-model.html) |
| The torque of the arm motors runs along live | Look inside the base: batteries, bearings and the selected part in yellow |

Both run in any current browser on PC and phone. Nothing has to be installed.

> [!NOTE]
> **Release 1.0 is a finished design, but nobody has built it yet.** It is checked in CAD and in simulation. If you build one, please share your results in the [issues](https://github.com/obotx/3D-printed-robot/issues).

## What it can do

| Property | Value |
| --- | --- |
| Height | 100 cm |
| Base | 38 × 30 cm, two driven wheels and two swivel wheels |
| Weight | About 14.5 kg with batteries |
| Load | 500 g at full reach |
| Reach | 49 cm from the column, 30 cm beyond the base |
| Height of the gripper | 16 to 113 cm above the floor |
| Arm | Travels 28 cm in and out, tilts 45° up and down |
| Column | Turns 160° each way |
| Gripper | Closes from the left and right, opens to 60 mm |
| Motors | 7 × RobStride EduLite 05, brushless, with gearbox and encoder |
| Computer | Raspberry Pi 4 or 5 with a CAN HAT |
| Power | 25.6 V LiFePO4 battery, red stop button |
| Cost | Roughly $1,000, of which $560 for the motors |

![Side and front view of the robot with all dimensions](docs/images/dimensions.png)

## How it works

<img src="docs/images/rack.jpg" width="49%" alt="Cutaway of a carriage: a red pinion runs on the teeth of the mast, rollers hold the carriage on the beam"> <img src="docs/images/gripper.jpg" width="49%" alt="The gripper holds a yellow can between two black pads">

- **The masts are the racks.** Each mast is a stack of printed beams with teeth on one side, pulled together by threaded rods. A 16-tooth pinion on each motor climbs up and down.
- **Two carriages tilt the arm.** When both move together, the arm rises. When one moves further than the other, the arm tilts. No extra motor is needed for that.
- **The arm is a rack too.** It slides in and out through both carriages. The gripper motor sits at its rear end as a counterweight and turns the gripper through a shaft inside the arm.
- **The gripper closes evenly.** One pinion moves both fingers by the same distance, so the object stays in the middle.
- **The whole column turns** on two large ball bearings in the base. All cables run through its hollow foot.
- **Without power the arm sinks slowly** instead of dropping, because the stop button connects the motors to a brake resistor.

![The complete robot with the names of its main parts](docs/images/overview.png)

## 141 printed parts

![All printed parts of the robot side by side](docs/images/parts.jpg)

49 different files, 7.4 kg of PETG and 0.1 kg of soft TPU, about 190 hours on a fast printer. Every file lies in its print direction, needs no supports and fits a 210 × 210 mm bed. The [print list](docs/02-print-list.md) links every part to the 3D viewer of GitHub.

## Build one

| Step | Guide |
| --- | --- |
| 1. Print the fit test, then all parts | [Print list](docs/02-print-list.md) |
| 2. Buy motors, bearings, rods and electronics | [Shopping list](docs/03-shopping-list.md) |
| 3. Put it together in seven steps | [Assembly](docs/04-assembly.md) |
| 4. Connect batteries, motors and Raspberry Pi | [Wiring](docs/05-wiring.md) |
| 5. Number the motors, check directions, press Home | [First start](docs/06-first-start.md) |

Read [Safety and open points](docs/08-safety.md) before you switch it on. All ten chapters are in the [documentation](docs/README.md), also as one [PDF](docs/build-guide.pdf).

| Carriage | Column rotation | Gripper |
| :---: | :---: | :---: |
| [![Exploded view of a carriage](docs/images/carriage.png)](docs/04-assembly.md#4-four-carriages) | [![Exploded view of the column rotation](docs/images/rotation.png)](docs/04-assembly.md#1-core-and-bearings) | [![Exploded view of the gripper](docs/images/gripper-exploded.png)](docs/04-assembly.md#7-arm-and-gripper) |
| **Base** | **Wiring** | **Cable route** |
| [![View into the open base](docs/images/base.png)](docs/04-assembly.md#2-base-and-wheels) | [![Wiring diagram](docs/images/wiring.png)](docs/05-wiring.md) | [![Cable route](docs/images/cable-route.png)](docs/05-wiring.md#cable-route) |

## Run the control program

The robot has a control page for phone and PC. It also runs without a robot, on any PC with Python 3:

```bash
git clone https://github.com/obotx/3D-printed-robot.git
cd 3D-printed-robot/software
python3 main.py --sim
```

Open `http://localhost:8080` and press Home.

![The control page with sliders for the arm, buttons for driving and a table of motor torque and temperature](docs/images/control-page.png)

A few lines of Python move the real robot:

```python
robot.goto(height=700, reach=450)   # mm
robot.wait()
robot.goto(yaw=90, tilt=15)         # degrees
robot.wait()
robot.goto(grip=20)                 # mm per finger
```

The program refuses every target in which the arm would touch the base, the top bridge or the floor. More in [Software](docs/07-software.md).

## Files

| Folder | Content |
| --- | --- |
| [stl](stl) | Print files |
| [step](step) | The same parts for CAD programs, and the complete robot |
| [print-list.csv](print-list.csv) | Pieces, material, walls, infill and weight |
| [docs](docs) | Documentation and the web pages |
| [software](software) | Control program for the Raspberry Pi, with tests |
| [cad](cad) | Source of all parts in Python (CadQuery) |
| [calc](calc) | Loads, stability and collision check |
| [web](web) | Source of the 3D model and the simulation |

**Download:** [everything](https://github.com/obotx/3D-printed-robot/archive/refs/heads/main.zip), [print files](https://github.com/obotx/3D-printed-robot/raw/main/docs/downloads/rack-robot-stl.zip), [CAD files](https://github.com/obotx/3D-printed-robot/raw/main/docs/downloads/rack-robot-step.zip) or the [build guide as PDF](https://github.com/obotx/3D-printed-robot/raw/main/docs/build-guide.pdf)

After unpacking "everything", open `docs/index.html` with a double click. The simulation and the 3D model also work without internet.

## Licence

© 2026 obotx, [CC BY-NC-SA 4.0](LICENSE). You may build, change and share this robot if you name obotx, share your changes under the same licence and do not make money with it.

The idea of stacked printed rack posts comes from the [AlohaMini](https://github.com/liyiteng/AlohaMini) lift (Apache 2.0). All parts here are newly drawn and none of its files are included. The web pages use [three.js](https://threejs.org) and the font [Barlow](https://github.com/jpt/barlow), see [licenses](licenses).
