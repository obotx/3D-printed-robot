# 1. Dimensions

The robot is 100 cm tall, weighs about 14.5 kg with batteries and lifts 500 g at up to 49 cm from its column.

![Side and front view of the robot with all dimensions](images/dimensions.png)

| Symbol | Meaning | Value |
| --- | --- | --- |
| H | Overall height, floor to top bridge | 1000 mm |
| L × W | Base length × width | 380 × 300 mm |
| h_b | Base box height; its top is 198 mm above the floor | 122 mm |
| S_Z | Vertical stroke of Z1 and Z2 | 605 mm |
| S_X | Horizontal stroke of the arm | 283 mm |
| R | Largest reach, column axis to fingers | 490 mm, also with a load of 500 g |
| R_b | Arm overhang beyond the base | 300 mm |
| h_TCP | Finger height, level arm | 305 to 910 mm |
| h_TCP | Finger height, tilted arm | 155 to 1135 mm |
| g | Gap between the masts for the arm | 105 mm |
| θ | Arm tilt from Z1 ≠ Z2 | ±45° |
| ψ | Column rotation on the base | ±160° |

The gripper opens to 60 mm. The camera on top stands above the 1000 mm line.

The masts are 50 × 40 mm. Fully printed columns need that section to stay stiff.

## How the axes work

![The complete robot with the names of its main parts](images/overview.png)

| Axis | Moves | Driven by |
| --- | --- | --- |
| Z1 | Carriage on the rear mast, up and down | Pinion on the rack of the rear mast |
| Z2 | Carriage on the front mast, up and down | Pinion on the rack of the front mast |
| X | Arm, in and out | Pinion on the rack under the arm; the motor rides on the rear arm carriage |
| ψ | Whole column, left and right | Two gears, 4:1 |
| Gripper | Both fingers, by the same distance | One pinion between two toothed bars, through a shaft in the arm |
| Wheels | Robot, ahead, back and turning | Two motors in the rear wheels, two free swivel wheels in front |

The arm hangs in two pivots, one per mast, 120 mm apart. When both carriages move together, the arm goes up and down. When they move by different distances, it tilts:

$$\tan\theta = \frac{z_2 - z_1}{120\ \text{mm}}$$

So no separate tilt motor is needed. Move the sliders Z1 and Z2 in the [3D model](https://obotx.github.io/3D-printed-robot/3d-model.html) to see it.

---

[All chapters](README.md) | Next: [Print list](02-print-list.md)
