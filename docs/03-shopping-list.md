# 3. Shopping list

The seven motors cost $560 and are the largest item. Expect roughly $1,000 for everything. Only the prices in the table were looked up (December 2026); the rest of that total is an estimate.

## Drives and electronics

| Item | Quantity | Details |
| --- | --- | --- |
| RobStride EduLite 05 motor, CAN 2.0 | 7 | $80 each at Seeed, €69.95 at OpenELAB. Brushless, with gearbox, encoder and driver inside |
| Cable with plug XT30(2+2)-F | 8 | One per motor and one spare. Seeed packs one with each motor; cut it to about 10 cm |
| Lever terminal for 3 wires, 0.2 to 4 mm² | 16 | Plus and minus branches to the motors |
| Raspberry Pi 4 or 5 | 1 | 1 GB is enough: $35 for the Pi 4, $45 for the Pi 5. Plus a microSD card |
| Waveshare RS485 CAN HAT | 1 | $14 |
| LiFePO4 battery, 12.8 V, 7 Ah | 2 | 151 × 65 × 95 mm including the terminals, approved for series connection, 15 A continuous. For example Power-Sonic PSL-SC-1270. Use right-angled 6.3 mm connectors: there are only 12 mm of room above |
| Charger for 25.6 V LiFePO4 (29.2 V) | 1 | 2 to 3 A |
| Charging socket | 1 | For a 16 mm hole |
| Main switch, 24 V DC, 16 A | 1 | Round, for a 20 mm hole |
| Fuse 15 A with holder | 1 | Sits directly at the battery plus |
| Converter 24 V to 5 V, 5 A | 1 | With USB-C output |
| Relay 24 V, 30 A, 5 pins | 1 | Car type with pins 30, 85, 86, 87 and 87a, plus a diode 1N4007 |
| Stop button, latching, opening contact (NC) | 1 | For a 22 mm hole |
| Brake resistor 2.2 Ω, 50 W | 1 | Aluminium housing |
| Inrush limiter NTC 5 Ω, 10 A | 1 | Disc with two wires |
| Resistor 120 Ω | 1 | End of the motor data line |
| Cable 2 × 1.5 mm², flexible | 6 m | Motor supply |
| Twisted pair 2 × 0.25 mm², flexible | 7 m | Motor data (CAN) |
| Coiled cable, 4 wires of 0.5 mm² | 1 | Arm motor to gripper motor. About 10 cm long, extends to at least 40 cm |
| USB camera board, 32 × 32 mm | 3 | Optional, the robot drives without them |

## Bearings and rods

| Item | Quantity | Used for |
| --- | --- | --- |
| Bearing 625 (5 × 16 × 5 mm) | 55, buy 60 | Rollers, pinion ends, swivel wheels |
| Bearing 626 (6 × 19 × 6 mm) | 2 | Gripper shaft |
| Bearing 608 (8 × 22 × 7 mm) | 4 | Swivel wheel axles |
| Bearing 6808 (40 × 52 × 7 mm) | 6 | Arm pivots, drive wheels |
| Bearing 6814 (70 × 90 × 10 mm) | 2 | Column rotation |
| Threaded rod M5, 1 m | 10 | Cut 8 to 796 mm (masts) and 2 to 556 mm (arm). The offcuts give 4 × 170 mm (column foot) and 16 × 20 mm (side roller pins) |
| Threaded rod M6, 1 m | 1 | Cut to 598 mm: gripper shaft |

## Screws, nuts and washers

| Size | Head | Quantity | Used for |
| --- | --- | --- | --- |
| M3 × 8 | Button | 16 | Drive motors |
| M3 × 10 | Button | 34 | Carriage and rotation motors, gripper camera |
| M3 × 12 | Socket | 16 | Roller adjustment |
| M3 × 20 | Socket | 2 | Top camera |
| M3 × 25 | Countersunk | 8 | Pivot caps |
| M3 × 25 | Socket | 4 | Fingers |
| M3 × 35 | Socket | 8 | Gripper motor, belly cover |
| M3 × 35 | Countersunk | 2 | Gripper cover |
| M3 nut |  | 36 |  |
| M4 × 8 | Button | 30 | Hubs on the motor discs |
| M4 × 16 | Button | 12 | Drive wheels |
| M4 × 25 | Socket | 16 | Lids |
| M4 nut |  | 16 |  |
| M5 × 16 | Button | 16 | Base boxes |
| M5 × 25 | Socket | 16 | Base boxes to the core |
| M5 × 25 | Countersunk | 8 | Drive brackets |
| M5 × 35 | Socket | 2 | Swivel wheels |
| M5 × 50 | Button | 3 | Pinions |
| M5 × 60 | Socket | 16 | Roller axles |
| M5 nut |  | 89, buy 100 |  |
| M5 washer |  | 80, plus 16 with 15 mm diameter | The large ones go under the mast nuts |
| M6 nut |  | 4 | Gripper shaft |
| M8 × 50 with lock nut and 3 washers | Hexagon | 2 | Swivel wheels |

> [!WARNING]
> The threads in the motors are short: 3 mm in the turning disc (M4) and 6 mm in the housing (M3). Use exactly these screw lengths, without washers. A longer screw can damage the motor.

Also needed:

- Silicone or PTFE grease for the racks
- Medium threadlocker for the M4 motor screws
- Contact glue for the finger pads
- Two battery straps and cable ties
- Four small screws each for the Raspberry Pi (M2.5) and the cameras (M2)

---

Previous: [Print list](02-print-list.md) | [All chapters](README.md) | Next: [Assembly](04-assembly.md)
