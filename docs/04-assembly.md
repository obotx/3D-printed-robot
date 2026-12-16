# 4. Assembly

The robot goes together in seven steps. Print everything first and keep the [screw list](03-shopping-list.md#screws-nuts-and-washers) at hand.

**Tools:** hex keys 2, 2.5, 3 and 4 mm, spanners 8, 10 and 13 mm, and a metal saw. One 3 mm hex key must be straight and at least 100 mm long.

**Threadlocker:** put medium threadlocker on the M4 screws in the motor discs and keep it off the plastic.

## 1. Core and bearings

![Exploded view of the column rotation: turntable with spindle, two 6814 bearings, core, spacer tube, rotation motor, pinion and large gear](images/rotation.png)

1. Push 16 M5 nuts into the side slots of the core, 8 M5 nuts into its underside and 4 M3 nuts into the top of its flange. A drop of glue holds them.
2. Press a 6814 bearing into the top. Slide the spacer tube in from below, then press in the second 6814.

The rotation motor follows in step 2, the turntable and the large gear in step 6.

## 2. Base and wheels

![View into the open base: batteries in the rear boxes; main switch, charging socket, rotation motor and space for converter, relay and fuse at the front left; Raspberry Pi and the hole for the main cable at the front right](images/base.png)

1. Screw each drive motor to its bracket with 8 × M3 × 8. Then press the 6808 bearing into the bracket; it covers these screws.
2. Push the wheel through the bearing and screw it to the motor disc with 6 × M4 × 16. Pull the tyre over the wheel.
3. Bolt the brackets under the two rear boxes with 4 × M5 × 25 countersunk each.
4. Press two 608 bearings with a spacer between them into each front box. Push the M8 × 50 up through the swivel fork, a washer, the bearings and another washer. Tighten the lock nut until the fork turns freely without play.
5. Fit the swivel wheels, each with two 625 bearings, the axle spacer and an M5 × 35.
6. Screw the Raspberry Pi with its HAT to the posts on the side wall of the front right box. Later there is too little room for the screwdriver.
7. Bolt each box to the core with 4 × M5 × 25 from the side and 2 × M5 × 16 through the floor. Join the boxes to each other with 8 × M5 × 16.
8. Lower the rotation motor from above into its opening in the front left box, with the plug pointing away from the core. Fix it with 8 × M3 × 10 from below and screw the 26-tooth pinion to its disc with 6 × M4 × 8.
9. Leave the lids off until the wiring is done. They take 4 × M4 × 25 each.

## 3. Two pivots between masts and arm

![Exploded view of a pivot: cap, bearing, mast plate with housing, spacer ring, bearing, arm plate with journal](images/pivot.png)

Two things must go in first, because nobody can reach them once the plates are joined:

1. Press 4 M5 nuts into the outer face of each plate B and fix them with a drop of glue.
2. Put a 625 bearing into the small seat of both mast plates and of one arm plate, and push an M5 × 50 through it from outside. These bolts hold the pinions later. The arm plate with the bolt belongs to the rear mast.

Then join the plates:

1. Press a 6808 bearing into both ends of the housing, with the spacer ring between them.
2. Put 4 M3 nuts into the arm plate from behind. Push its journal through both bearings and fix it with the cap and 4 × M3 × 25 countersunk. The pivot must turn freely without play.

## 4. Four carriages

![Exploded view of a mast carriage: plate B, roller axles, beam with rack, pinion, pinion hub, plate A and motor](images/carriage.png)

Both mast carriages and the rear arm carriage have a motor. The front arm carriage only has rollers. The plugs of the mast motors point to the rack side, the plug of the arm motor points up.

1. Put an M5 nut into the hexagon of the pinion hub, then screw the hub to the motor disc with 6 × M4 × 8.
2. Fix the motor to plate A with 8 × M3 × 10 from inside. Push the pinion and its spacer onto the hub.
3. Put two M3 nuts and two M3 × 12 push screws into the edge of every plate.
4. Join plate A and plate B with four M5 × 60 with washers. Each carries a ring, a 625 bearing, the tube, a second 625 and a ring.
5. Tighten the M5 × 50 into the pinion hub and hold the pinion meanwhile. The long hex key reaches the bolt through the side roller openings of the neighbouring carriage.
6. Only when all three of these bolts are tight, fit the side rollers: a 625 bearing on a 20 mm pin, two in each plate.
7. Slide a beam through. With the M5 × 60 slightly loose, turn the push screws until all rollers touch the beam without play. Then tighten the M5 × 60.

If a carriage still moves sideways, swap the rings on the motor side for roller_ring_thin. If it jams, use roller_ring_thick.

## 5. Masts

1. Push four 796 mm rods per mast up through the turntable, with a large washer and a nut below. Nothing may stick out underneath: the gap to the base is only 3 mm.
2. Lay the main cable into the channel of the turntable before the rear mast goes on, with about 2 m above and 70 cm below. It comes up in the groove at the back of the mast. Place the soft bumper around the foot, then stack key and beam four times per mast. The racks of both masts face each other. Turn all beams the same way, so that the cable groove runs through.
3. Slide the two carriage units on from the top. The unit with two motors goes on the rear mast, with the arm motor below.
4. Fit the top bridge with two keys, large washers and nuts. Tighten all nuts evenly: hand-tight plus one full turn. Repeat the check after a day, because printed parts settle.

## 6. Column onto the base

1. Put the base on two blocks so that you can reach its underside.
2. Point the front mast forwards and lower the spindle into the core, with the main cable hanging down through it. In this position the stop block on the core fits into the groove of the turntable. Do this with two people.
3. Pull the cable through the large gear and push the gear on from below. Its two keys fit into the slots of the spindle.
4. Put the four 170 mm rods through, with washers and nuts at both ends. Tighten evenly until the column has no play and still turns easily.

## 7. Arm and gripper

![Exploded view of the rear end of the arm: motor, shaft hub, M6 lock nut, arm tail, key and short beam](images/arm-tail.png)

1. Put an M6 nut into the shaft hub and screw the hub to the motor disc with 6 × M4 × 8. Screw the 598 mm shaft into the nut and lock it with a second M6 nut.
2. Drop two M5 nuts into two diagonally opposite pockets of the arm tail. Push the shaft through the tail and fix the motor with 4 × M3 × 35 from the arm side.
3. Screw the two 556 mm rods into these nuts. Slide a key and the beam_segment_short onto rods and shaft, then twice a key and a beam_segment, all beams turned the same way.
4. Push the arm from behind through both arm carriages, with the rack facing down. Turn the arm motor by hand while the pinion engages.

![Exploded view of the gripper: arm, short key, body, camera bracket, bearing, pinion between two M6 nuts, toothed bars, cover and the two fingers that close from the left and right](images/gripper-exploded.png)

1. Put two M3 nuts into the back of the gripper body and press in a 626 bearing. Fit the body to the arm with the short key, washers and nuts: hand-tight plus one turn. The two small holes for the camera bracket face up, so that the fingers close from the left and right.
2. Screw an M6 nut, the pinion with its pocket towards the arm, and another M6 nut onto the shaft. The pinion sits just clear of the body. Lock both nuts against it.
3. Put the M3 × 25 into the toothed bars from behind. Lay in both bars at the same time, so that both stick out equally.
4. Fit the cover with the second 626 and 2 × M3 × 35, then the fingers. Glue on the soft pads last.

> [!IMPORTANT]
> Before you connect any power, move every axis by hand over its full travel. Nothing may rub or jam.

---

Previous: [Shopping list](03-shopping-list.md) | [All chapters](README.md) | Next: [Wiring](05-wiring.md)
