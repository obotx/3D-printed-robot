# 8. Safety and open points

> [!CAUTION]
> Nobody has built this robot yet. It is checked in CAD and in simulation only. Read this page before you switch it on.

## Safety

- **The arm sinks without power.** It has no mechanical brake and tips towards its heavier end: the gripper when the arm is far out, the rear motor when the arm is pulled in. Keep both ends clear. Press Park before you switch off, because in that position the arm is in balance.
- **The stop button is not a certified safety device.** Nobody should be within reach of the arm while it moves.
- **The carriages push with up to 130 N.** Keep fingers away from racks, pinions, the top bridge and the turntable.
- **The control page has no password.** Anyone in the same network can move the robot, so use a network you trust.
- **Load limit:** 500 g over the whole reach. Drive only on level ground and with the arm low.
- **The gripper holds by friction.** When the motors lose power, the object can fall out. Keep hands and feet away from below it.
- **Batteries:** use only a LiFePO4 charger with 29.2 V and stay nearby while charging.

## Test these points first

The design is checked on the computer: no parts touch in 210 random positions that the software allows, every print file is closed and has no area that starts in mid-air, and the control software passes 25 tests with simulated motors. The following can only be tested on the real robot.

| Open point | Estimate | Test |
| --- | --- | --- |
| Sinking speed after the stop button | 5 to 7 cm per second | First from 2 cm height, then from 20 cm |
| Movement of the fingers under 500 g | 1 to 3 mm | Ruler next to the fingers |
| Grip on smooth objects | Holds about 2 kg with dry pads | Lift 500 g by 2 cm first. It must not slip |
| Motor temperature while holding 500 g at full reach | None | Watch the temperature on the control page for an hour. Above 60 °C, screw a 70 × 70 mm aluminium plate to the back of both mast motors (4 × M3 threads). The software stops the robot at 75 °C, because PETG softens at about 80 °C |
| Fit of bearings and nuts | Depends on the printer | Print fit_test before anything else |
| Turning direction of the motors | Derived from the drawing | `jog.py`, see [First start](06-first-start.md) |

---

Previous: [Software](07-software.md) | [All chapters](README.md) | Next: [Design basis](09-design-basis.md)
