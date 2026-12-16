# 5. Wiring

![Wiring diagram: batteries, fuse and main switch feed the converter for the Raspberry Pi and, through stop button, relay and inrush limiter, the supply of the seven motors; the CAN data line runs from the Raspberry Pi past all motors and ends in a 120 ohm resistor](images/wiring.png)

The stop button interrupts the relay coil. When you press it, switch off or lose power, the relay takes the 24 V off all motors and connects them to the brake resistor. The sinking arm then drives its motors as generators, so it sinks slowly instead of dropping. The Raspberry Pi stays on when you press the button. After you release it, nothing moves until you push both carriages down and press Home again.

- Put the fuse directly at the battery plus.
- Charge both batteries fully before you connect them in series for the first time.
- Connect the charging socket across both batteries, behind the fuse. Charge only with the main switch off.
- Every motor has one plug with four contacts: plus, minus, CAN H and CAN L. Connect it to the main cable with about 10 cm of wire: plus and minus with lever terminals, the two CAN wires soldered.
- The data line must be one line without long branches, in the order of the motor numbers 1 to 7. The 120 Ω resistor belongs between CAN H and CAN L at its far end, at the gripper motor. The 120 Ω jumper on the HAT stays on.
- Solder the diode across the relay coil, with its ring at pin 86.
- The inrush limiter gets hot in use. Mount it in the middle of the front right box, where it has at least 3 cm of free air to printed parts and cables.

> [!WARNING]
> Before you plug in the first motor, measure each plug: 24 to 29 V with the right polarity, and 0 V with the stop button pressed. Swapped wires destroy a motor.

## Cable route

![The robot from behind with the cable drawn in blue: out of the hollow spindle, up the groove of the rear mast, over the top bridge, two hanging loops to the mast motors, a link to the arm motor and a coiled cable on the arm to the gripper motor](images/cable-route.png)

Converter, relay and fuse sit in the front left box, with slots for cable ties in the floor. The main switch and the charging socket go into its side wall. The Raspberry Pi stands upright on the side wall of the front right box, with the USB ports towards the front and the power socket on top.

1. In the base, run the cable to the rotation motor and through the round windows to both rear boxes. The wheel motors are reached through the floor holes beside the batteries.
2. Lead it through the hole in the floor of the front right box and over the belly cover to its centre. Fix it there with a cable tie.
3. Run it straight up through the hollow spindle and leave it loose inside, because it twists by 160° each way.
4. Press it into the groove on the back of the rear mast, all the way up, and lead it through the slot onto the top bridge. Fix it with cable ties at the pairs of holes.
5. One loop of 76 cm hangs from the edge of the bridge to the rear mast motor. The data wires run down to the motor and back up in this loop. A second loop of 76 cm hangs on the other side to the front mast motor, and a 20 cm link goes on to the arm motor.
6. The coiled cable lies on top of the arm and runs from the rear arm carriage to the gripper motor.

Move all axes by hand again before you shorten anything. No loop may touch a rack or a pinion. Then close the belly cover with 4 × M3 × 35 and screw on the lids.

---

Previous: [Assembly](04-assembly.md) | [All chapters](README.md) | Next: [First start](06-first-start.md)
