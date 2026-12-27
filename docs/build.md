# How it is built

How every part is held, in what order the robot goes together, and what is still open. About a 7 minute read.
Everything here comes from two files, `robot/params.py` (parts) and `robot/screws.py` (screws). The simulation, the pictures, the CAD and the parts list use the same two.

**Still true: nothing has been built.** These are drawings and calculations that agree with each other.

## 1. How the hand is attached

The hand turns like the blade of a pocketknife, and it is held on both sides.

![the hand hinge](../results/web/7_hand_joint.jpg)

1. The hinge motor (RS00) sits in a metal sleeve at the end of the forearm and is bolted to a 5 mm wall.
2. A metal disc is screwed to the turning face of that motor. An arm goes from the disc across the slot.
3. The far end of the arm is a 12 mm pin. It turns in a ball bearing in the other side of the slot, so the motor does not carry the hand alone.
4. The arm has a small shelf. The hand gets its own adapter plate, and four screws join the plate to the shelf. A gripper with the same plate would fit too.

The wheel's motor bolts to the other side of the same 5 mm wall. Bumps from the floor go through that wall into the forearm and skip the small hinge motor.

## 2. How every joint is attached

Each motor is held at two places: its case is bolted to one part, and its turning face is bolted to the next part.

| Joint | Motor | The case is bolted to | The turning face carries |
|---|---|---|---|
| Hip, sideways | RS03 | frame, 4 x M4 | hip bracket, 6 x M4. A pin at its other end runs in a 6202 bearing |
| Hip, forward | RS04 | hip bracket, 10 x M4 | thigh, 9 x M5 and 3 steel pins |
| Knee | RS04 | thigh, 10 x M4 | knee arm, 9 x M5 and 3 steel pins, then the shin |
| Back wheel | RS06 | shin, 4 x M3 | wheel hub, 6 x M4 |
| Shoulder, forward | RS03 | shoulder plate, 4 x M4 | shoulder bracket, 6 x M4 |
| Shoulder, sideways | RS03 | shoulder bracket, 4 x M4 | arm bracket, 6 x M4 |
| Arm twist | RS06 | arm bracket, 4 x M3 | upper arm, 6 x M4 |
| Elbow | RS03 | upper arm, 4 x M4 | elbow arm, 6 x M4, then the forearm |
| Hand hinge | RS00 | forearm, 4 x M3 | hinge, 6 x M3. Its pin runs in a 6701 bearing |
| Front wheel | RS06 | forearm, 4 x M3 | wheel hub, 6 x M4 |

There are 36 metal parts, 4 bearings and 372 screws. Sizes and lengths are in [bom.csv](../bom.csv).

## 3. The order it goes together

`python robot/assembly.py` walks through these steps. At each one it checks that the new part can slide in without hitting what is already there,
and that every screw has a free path for itself, its head and a key. Left side shown; the right side is the same.

**Back leg, on the table**

1. Press the front hip bearing into its block. Press the hand hinge bearing into the hand slot.
2. Wheel motor onto the shin (4 x M3x25). Hub into the wheel (8 x M4x18). Wheel over its motor (6 x M4x10).
3. Knee motor into the thigh (10 x M4x25). Knee arm onto the motor (9 x M5x12). Shin onto the knee arm (4 x M5x30).

**Hip**

4. Hip motor into the hip bracket (10 x M4x18). Slide the bearing block onto the bracket's pin.
5. Sideways hip motor into the frame, in from the side and then back into its hole (4 x M4x16).
6. Slide the whole hip in from the side (6 x M4x14 at the motor, 4 x M5x20 at the block).
7. Hang the leg on the hip motor (9 x M5x16).

**Shoulder**

8. Shoulder block onto the front of the frame, screwed from inside the body (8 x M5x18).
9. Shoulder motor onto its plate (4 x M4x20), and the plate onto the block (4 x M5x12).
10. Shoulder bracket onto the motor (6 x M4x12). Second shoulder motor into the bracket (4 x M4x18).

**Arm, on the table**

11. Twist motor into the arm bracket (4 x M3x30). Upper arm onto it, with a long key through the tube (6 x M4x12).
12. Elbow motor into the upper arm (4 x M4x18). Elbow arm onto the motor (6 x M4x14).
13. Hinge motor into the forearm (4 x M3x6), then the wheel motor over those screws (4 x M3x25). Hub and wheel as at the back.
14. Hinge onto its motor (6 x M3x10). Hand slot over the free end of the hinge, screwed to the forearm (6 x M3x8).
15. Adapter plate onto the hand (4 x M3x10, flat heads). Hand onto the hinge (4 x M4x8).
16. Forearm onto the elbow arm (4 x M5x30). Whole arm onto the shoulder (6 x M4x14).

**Body**

17. Strap in the battery and the computer from below. Close the hatch (16 x M3x6, flat heads).
18. Wiring along the back, both halves of the shell, then the head, screwed on through its open front (4 x M4x12).

To change the battery, take off the front half of the shell and the hatch.

## 4. What the motors dictate

Measured on RobStride's own [manuals and 3D models](https://github.com/RobStride/Product_Information). Every screw that goes into a motor was compared
with the holes in those models and lands on one.

| | RS00 | RS03 | RS04 | RS06 |
|---|---|---|---|---|
| Turning face | 6 x M3 on 27 mm | 6 x M4 on 30.36 mm | 9 x M5 on 36 mm, plus 3 pins of 6 mm | 6 x M4 on 24 mm |
| Back of the case | 4 x M3 on 38 mm | 4 x M4 on 98 mm | 10 x M4 on 106 mm | 4 x M3 on 82 mm |
| From the turning face to the back surface | 52.1 mm | 42.0 mm | 39.5 mm | 34.5 mm |

Four things are easy to miss, and all of them changed the design:

- **A ring that stands still.** On the RS03 and RS06, part of the case is level with the turning face. A flat plate bolted there would rub. On the RS04
  the case is only 0.5 mm lower. So every bracket has a 1 mm step around the turning face.
- **The RS04's pins** stick out 3 mm. The parts bolted to it need three fitted 6 mm holes.
- **The plugs come out of the side.** Each bracket has an opening for one plug, with 17 mm of room for the plug and its wires.
- **Screws that are too long** hit the bottom of the hole and never clamp. Use the lengths listed.

## 5. The checks

| Command | What it answers |
|---|---|
| `python robot/connected.py` | Is every part held by something, with screws that sit in metal? Does anything rub on a motor or block a plug? |
| `python robot/assembly.py` | Can it be put together in this order, and can every screw be reached? |
| `python robot/strength.py` | Are the screws, tubes, brackets and bearings strong enough for the largest forces in the simulation? |
| `python robot/clearance.py`, then with `ranges` or `covers` | Does anything hit anything while it moves? |
| `python cad/build_cad.py screws` | Does every screw fit its hole in the real CAD solids? |

The strength check uses the worst of seven hard runs (shoves, extra weight, a weight in each hand, noise with delay), with the load in the worst direction and every joint
motor at full torque. The goal is twice the strength needed, and 1.5 times for bearings. All 59 checks pass. The weakest are the front hip bearing (2.0), the knee arm (2.2)
and the screws between hip motor and thigh (2.2).

The hand hinge motor is limited to 8 N.m of its 14. At full torque it could tear the screws out of the printed hand, and the robot never needed more than 5.

## 6. What is still open

**Ask RobStride before ordering metal**

- How much sideways force and tilting can each motor's own bearing take? They publish nothing. The largest loads are 91 N.m of tilting at the hip (RS04), 55 at the knee
  (RS04), 33 at the shoulder (RS03) and arm twist (RS06), and about 380 N sideways at a back wheel (RS06). **This is the biggest open question.**
- How deep are the RS04's front threads? The drawing says 6.5 mm and the 3D model 3.5 mm. The screws here fit both.

**Not designed yet**

- Cable routes. There is room at each plug, but no path along the limbs and through the joints.
- The printed covers in the pictures. They have no fixing points and are not in the CAD. They would add about 1.5 kg to the 35.8 kg.
- Weight-saving pockets. The weights assume them, but the CAD parts are drawn solid. Made as drawn, the metal would weigh about 2.8 kg more.
- Where cameras, computer boards and the emergency stop are fixed inside their boxes.

**Not proven**

- The strength numbers are hand calculations. They leave out sharp corners, weld fatigue, drops and heat. A stress analysis (FEA) should come before cutting metal.
- The checks look at 15 mm of free room behind each screw, but not at room to swing the key. About 60 screws need a short key.
- The thumb of the real hand has to fold across the palm to fit the slot. That was measured on the maker's CAD, not on a real hand.

The first thing to build is still **one back leg**. It tests the motors, the knee and hip joints, and most of these questions, before the rest is ordered.
