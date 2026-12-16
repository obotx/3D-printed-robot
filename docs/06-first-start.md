# 6. First start

You can try the robot before anything is built. Open the [simulation](https://obotx.github.io/3D-printed-robot/simulation.html): it shows the whole robot in 3D and follows the limits, homing steps and motor settings of the software. The real control page also runs without a robot, see [Software](07-software.md#try-it-without-a-robot).

1. **Prepare the Raspberry Pi.** Install Raspberry Pi OS, copy the [software](../software) folder onto it, run `bash setup_pi.sh` there and restart. The script switches on the CAN HAT. If your HAT was bought before August 2019, first change the two values that the script names.
2. **Number the motors.** Plug in one motor at a time and run `python3 tools/set_id.py yaw`. Repeat with `wheel_l`, `wheel_r`, `z1`, `z2`, `x` and `grip`. Label each motor.
3. **Look for all motors.** Plug in all seven and run `python3 tools/scan.py`. It must list the numbers 1 to 7.
4. **Check the directions.** Lift the wheels off the ground, let both carriages rest on their bumpers and slide the arm to the middle of its travel. Run `python3 tools/jog.py z1`, then the same for the other six names. Each axis moves a little, and the screen shows which way it should go. If one goes the wrong way, change its `sign` in `rackbot/config.py` and repeat.
5. **Test the stop button.** Raise one carriage with `jog.py`, then press the button while the motor holds. The arm must sink slowly onto the bumper.
6. **Home the robot.** Empty the gripper, push both carriages down, point the arm straight forward over the swivel wheels and keep 50 cm free behind the column. Start `python3 main.py`, open `http://<name of the Pi>.local:8080` on a phone or PC in the same network and press Home. The robot finds the zero points by itself.
7. **Start without a load.** Try every slider on the page, then 100 g, then 500 g. To hold an object, set the gripper 5 mm per finger narrower than the object. If the arm is not level after homing, correct `TRIM` in `config.py`.

When everything works, `sudo systemctl enable --now rackbot` starts the control page every time the Pi boots. Before switching off, press Park and then Motors off.

The next chapter explains the control page and shows how to write your own programs.

---

Previous: [Wiring](05-wiring.md) | [All chapters](README.md) | Next: [Software](07-software.md)
