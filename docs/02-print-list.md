# 2. Print list

The robot needs 141 pieces from 49 files: 7.4 kg of PETG and 0.1 kg of TPU. Every file lies in its print direction, needs no supports and fits a 210 × 210 mm bed.

![All 141 printed pieces side by side](images/parts.jpg)

- **Material:** PETG. PLA softens next to the motors. Files marked TPU need soft filament (95A).
- **Settings:** nozzle 0.4 mm, layer 0.2 mm. Walls and infill are in the table.
- **Test first:** print fit_test and fit_test_ring. A 625 bearing and an M5 nut should press in by hand, and the ring should slide onto the hexagon without play. If not, correct the hole size (horizontal expansion) in the slicer before you print more.
- **Arm beams:** print two beam_segment and the beam_segment_short lighter, with 3 walls and 12 % infill. The eight mast beams keep 4 walls and 20 %.
- **Time:** about 190 hours on a fast printer (40 g/h), about 380 hours on an older one (20 g/h).

Click a file name to turn the part in the 3D viewer of GitHub. The same list is in [print-list.csv](../print-list.csv), and the [step](../step) folder has every part for CAD programs.

| Group | File | Pieces | Size on the bed, mm | Walls / infill | g each |
| --- | --- | --- | --- | --- | --- |
| Test first | [fit_test](../stl/fit_test.stl) | 1 | 66 × 24 × 18 | 4 / 30 % | 13 |
| Test first | [fit_test_ring](../stl/fit_test_ring.stl) | 1 | 22 × 22 × 8 | 4 / 30 % | 3 |
| Masts and arm | [beam_segment](../stl/beam_segment.stl) | 10 | 52 × 188 × 40 | 4 / 20 % | 194 |
| Masts and arm | [beam_segment_short](../stl/beam_segment_short.stl) | 1 | 52 × 151 × 40 | 3 / 12 % | 114 |
| Masts and arm | [joint_key](../stl/joint_key.stl) | 13 | 22 × 18 × 16 | 4 / 60 % | 6 |
| Masts and arm | [top_bridge](../stl/top_bridge.stl) | 1 | 186 × 201 × 22 | 4 / 20 % | 207 |
| Masts and arm | [bumper](../stl/bumper.stl) (TPU) | 2 | 64 × 55 × 14 | 2 / 15 % | 13 |
| Masts and arm | [arm_tail](../stl/arm_tail.stl) | 1 | 50 × 50 × 34 | 5 / 40 % | 56 |
| Masts and arm | [shaft_hub](../stl/shaft_hub.stl) | 1 | 30 × 30 × 14 | 6 / 100 % | 5 |
| Carriages | [plate_a](../stl/plate_a.stl) | 4 | 110 × 112 × 13 | 5 / 40 % | 74 |
| Carriages | [plate_b_mast](../stl/plate_b_mast.stl) | 2 | 97 × 112 × 20 | 5 / 40 % | 84 |
| Carriages | [plate_b_arm](../stl/plate_b_arm.stl) | 2 | 97 × 112 × 26 | 5 / 40 % | 98 |
| Carriages | [pivot_cap](../stl/pivot_cap.stl) | 2 | 45 × 45 × 2 | 4 / 30 % | 3 |
| Carriages | [pivot_spacer](../stl/pivot_spacer.stl) | 2 | 45 × 45 × 3 | 4 / 30 % | 1 |
| Carriages | [pinion_hub](../stl/pinion_hub.stl) | 3 | 30 × 30 × 38 | 6 / 100 % | 9 |
| Carriages | [pinion](../stl/pinion.stl) | 3 | 27 × 27 × 18 | 6 / 100 % | 7 |
| Carriages | [pinion_spacer](../stl/pinion_spacer.stl) | 3 | 10 × 10 × 13 | 4 / 30 % | <1 |
| Carriages | [roller_tube](../stl/roller_tube.stl) | 16 | 8 × 8 × 25 | 4 / 30 % | <1 |
| Carriages | [roller_ring](../stl/roller_ring.stl) | 32 | 8 × 8 × 4 | 4 / 30 % | <1 |
| Gripper | [gripper_body](../stl/gripper_body.stl) | 1 | 52 × 62 × 32 | 4 / 40 % | 56 |
| Gripper | [gripper_cover](../stl/gripper_cover.stl) | 1 | 52 × 62 × 7 | 4 / 30 % | 18 |
| Gripper | [gripper_bar](../stl/gripper_bar.stl) | 2 | 12 × 64 × 22 | 5 / 100 % | 14 |
| Gripper | [gripper_pinion](../stl/gripper_pinion.stl) | 1 | 24 × 24 × 9 | 6 / 100 % | 3 |
| Gripper | [joint_key_short](../stl/joint_key_short.stl) | 1 | 22 × 18 × 11 | 4 / 30 % | 4 |
| Gripper | [finger](../stl/finger.stl) | 2 | 34 × 21 × 62 | 5 / 60 % | 19 |
| Gripper | [finger_pad](../stl/finger_pad.stl) (TPU) | 2 | 24 × 42 × 2 | 4 / 30 % | 2 |
| Rotation | [turntable](../stl/turntable.stl) | 1 | 186 × 201 × 158 | 5 / 30 % | 522 |
| Rotation | [core](../stl/core.stl) | 1 | 192 × 192 × 141 | 4 / 20 % | 506 |
| Rotation | [spindle_spacer](../stl/spindle_spacer.stl) | 1 | 77 × 77 × 112 | 4 / 100 % | 107 |
| Rotation | [yaw_gear](../stl/yaw_gear.stl) | 1 | 159 × 159 × 19 | 5 / 40 % | 160 |
| Rotation | [yaw_pinion](../stl/yaw_pinion.stl) | 1 | 42 × 42 × 24 | 5 / 100 % | 18 |
| Rotation | [belly_cover](../stl/belly_cover.stl) | 1 | 192 × 192 × 29 | 4 / 30 % | 125 |
| Base | [base_front_left](../stl/base_front_left.stl) | 1 | 190 × 150 × 112 | 4 / 20 % | 442 |
| Base | [base_front_right](../stl/base_front_right.stl) | 1 | 190 × 150 × 112 | 4 / 20 % | 454 |
| Base | [base_rear_left](../stl/base_rear_left.stl) | 1 | 190 × 150 × 112 | 4 / 20 % | 439 |
| Base | [base_rear_right](../stl/base_rear_right.stl) | 1 | 190 × 150 × 112 | 4 / 20 % | 439 |
| Base | [lid_front_left](../stl/lid_front_left.stl), [lid_front_right](../stl/lid_front_right.stl) | 1 + 1 | 190 × 150 × 10 | 3 / 12 % | 118 |
| Base | [lid_rear_left](../stl/lid_rear_left.stl), [lid_rear_right](../stl/lid_rear_right.stl) | 1 + 1 | 190 × 150 × 10 | 3 / 12 % | 118 |
| Base | [estop_collar](../stl/estop_collar.stl) (yellow) | 1 | 48 × 48 × 14 | 4 / 30 % | 20 |
| Base | [camera_bracket](../stl/camera_bracket.stl) | 2 | 36 × 52 × 15 | 4 / 30 % | 10 |
| Wheels | [drive_bracket_left](../stl/drive_bracket_left.stl), [drive_bracket_right](../stl/drive_bracket_right.stl) | 1 + 1 | 70 × 66 × 65 | 5 / 40 % | 82 |
| Wheels | [wheel](../stl/wheel.stl) | 2 | 72 × 72 × 45 | 5 / 40 % | 81 |
| Wheels | [tyre](../stl/tyre.stl) (TPU) | 2 | 80 × 80 × 22 | 3 / 20 % | 23 |
| Wheels | [caster_fork](../stl/caster_fork.stl) | 2 | 46 × 32 × 55 | 5 / 50 % | 33 |
| Wheels | [caster_wheel](../stl/caster_wheel.stl) | 2 | 48 × 48 × 16 | 4 / 30 % | 19 |
| Wheels | [caster_tyre](../stl/caster_tyre.stl) (TPU) | 2 | 56 × 56 × 16 | 3 / 20 % | 12 |
| Wheels | [caster_spacer](../stl/caster_spacer.stl) | 2 | 12 × 12 × 16 | 4 / 30 % | 1 |
| Wheels | [caster_axle_spacer](../stl/caster_axle_spacer.stl) | 2 | 8 × 8 × 6 | 4 / 30 % | <1 |

Two more files, [roller_ring_thin](../stl/roller_ring_thin.stl) and [roller_ring_thick](../stl/roller_ring_thick.stl), only serve to set the play of the side rollers.

---

Previous: [Dimensions](01-dimensions.md) | [All chapters](README.md) | Next: [Shopping list](03-shopping-list.md)
