# 9. Design basis

## Ready-made designs

The lift of the open AlohaMini1 robot is the closest ready-made match: stacked printed posts with an integrated rack, up to 60 cm of travel and 5 kg of lift. This robot uses the same principle and tooth size (module 1.5). The AlohaMini files do not fit two coupled masts and a tilting arm, so all parts here are newly drawn and none of those files are included.

## Rack and pinion

![Cutaway of a mast carriage: the red pinion runs on the rack that is part of the mast, four rollers guide the carriage](images/rack.jpg)

One beam design serves all three axes. Ten pieces are 188.5 mm long and carry exactly 40 teeth. The short beam at the rear end of the arm is 150.8 mm long and carries 32 teeth, so the rack continues across all joints. Threaded rods inside pull the beams together. The 16-tooth pinion moves an axis 75.4 mm per motor turn.

## Gripper

![The gripper holds a can between its two soft pads](images/gripper.jpg)

One pinion moves both fingers by the same distance, so the object stays in the middle of the arm. The motor presses each finger with up to 21 N. With a friction coefficient of 0.5, the two pads can carry about 2 kg, four times the rated load.

## Motor loads

The motor manual allows 1.1 N·m of continuous torque at standstill, with a 70 × 70 mm heat sink. With a level arm the two mast motors need:

| Load case | Rear mast Z1 | Front mast Z2 |
| --- | --- | --- |
| Empty, arm pulled in (207 mm) | 0.44 N·m | −0.03 N·m |
| 500 g at 490 mm | −0.14 N·m | 0.61 N·m |

A minus sign means that the motor holds the carriage down instead of up.

## Stability

On level ground the calculated safety factor against tipping is at least 6.6 in both load cases, also with the arm turned sideways.

## Control

One Raspberry Pi does all the control work. Every motor controls its own position, and the Pi sends new targets 50 times per second. A ROS 2 node is not included.

The numbers come from [calc/statics.py](../calc/statics.py) and [calc/estimates.py](../calc/estimates.py).

## Sources

- [RobStride EduLite 05 at Seeed Studio](https://www.seeedstudio.com/Robostride-05-Edulite-Actuator-p-6667.html) and [at OpenELAB](https://openelab.io/products/robstride-edulite-05-youth-edition): price and data
- [RobStride product information](https://github.com/RobStride/Product_Information): motor manual and 3D model
- [AlohaMini](https://github.com/liyiteng/AlohaMini): printed lift, Apache 2.0 license
- [Waveshare RS485 CAN HAT](https://www.waveshare.com/rs485-can-hat.htm) and its [setup page](https://www.waveshare.com/wiki/RS485_CAN_HAT)
- [Raspberry Pi prices, October 2026](https://raspberry.tips/en/raspberrypi-infos/raspberry-pi-prices-lifecycle)
- [Power-Sonic PSL-SC-1270](https://www.power-sonic.com/?p=5162): battery data

---

Previous: [Safety and open points](08-safety.md) | [All chapters](README.md) | Next: [Change the design](10-change-the-design.md)
