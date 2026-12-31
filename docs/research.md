# Research and design notes, v0

26 December 2026, updated on the 28th after the hand's motors, wiring and electronics were designed. Prices and product claims were read on the 26th, except where noted.

## 1. Has anyone done this?

Partly. "Nobody has pulled off a quadruped-to-humanoid transform" is no longer safe to say.

| Robot | What it does | Hands on the limbs that drive? |
|---|---|---|
| [PrimeBOT Qiyuan T1](https://robots-daily.com/primebot-q1-and-t1-start-at-rmb-19999-getting-families-to-keep-using-them-is-the-hard-part/) (2026) | Reported to switch between quadruped and wheeled humanoid. About 1 m and 16 kg. On sale since 20 September from RMB 19,999, about $3,000 | [One spec page](https://specslib.com/en/humanoids/primebot-t1/) says no dexterous hands. All claims trace to the company; I found no independent test |
| [LimX W1](https://medium.com/@limxdynamics/limx-dynamics-w1-evolves-into-a-biped-robot-8ceb3f185962) (2024) | 40 kg wheeled quadruped that stands to 1.52 m; the company says the switch takes 1 s or less | No |
| [ETH Zurich, CoRL 2023](https://proceedings.mlr.press/v229/schwarke23a.html) | Wheeled-legged quadruped on two wheels, on real hardware: opened push doors 15+ times in a row, moved packages 5+ times | No, it pushes with its front limbs |
| [X2-N](https://arxiv.org/abs/2604.21541) (HKUST and Agibot, 2026) | 30.7 kg, 1.30 m humanoid. Its ankle roll joint lays each wheel flat, so the wheel becomes the foot | It has separate arms, but no four-legged mode |
| [WPI shin extension](https://spectrum.ieee.org/quadrupedal-robot-shins-turns-biped) | Quadruped stands using a stick on each shin | Planned gripper |

**The gap that still looks open:** a robot whose driving limbs become arms with working, fingered hands, switching by itself.
I did not find one. That is a search result, not proof. One search summary mentioned a passive wheel that doubles as a gripper
for wheel-legged robots, and I could not locate the paper. Do a proper paper and patent search before claiming a first.

## 2. Motors

The AKE90-8 is strong, but it is sold as a bare motor. Its [datasheet](https://img.cubemars.com/products/cubemars-product-parameter/AKE90-8-KV35.pdf)
lists three phase wires and no driver, so each one also needs a 72 A-class driver and an encoder.

| | [CubeMars AKE90-8](https://img.cubemars.com/products/cubemars-product-parameter/AKE90-8-KV35.pdf) | [RobStride RS04](https://github.com/RobStride/Product_Information) | [CubeMars AK10-9 V3](https://img.cubemars.com/products/cubemars-product-parameter/AK10-9-V3.0-KV60.pdf) | RobStride RS06 |
|---|---|---|---|---|
| Peak torque | 170 N.m | 120 N.m | 53 N.m | 36 N.m |
| Rated torque | 55 N.m | 35 to 40 N.m | 18 N.m | 11 N.m |
| Continuous torque while stalled, maker's rating | not published | 28.5 N.m | not published | 8 N.m |
| No-load speed | 210 rpm | 200 rpm | about 250 rpm (graph) | 480 rpm |
| Mass | 1.40 kg | 1.51 kg | 0.94 kg | 0.615 kg |
| Driver and encoders inside | no | yes | yes | yes |
| Price seen | $589 | $255 | $799 | $210 |

- RobStride publishes torque-speed curves, stall-time limits, output inertia and STEP files. The simulation uses those measured curves.
- **Size joints to the stall-continuous figure, not the headline.** An RS03 is sold as 60 N.m, is rated 21 N.m moving, and 13 N.m while stalled.
- Those ratings were measured with the motor bolted to an aluminium heat-sink plate, about 200 x 200 mm. Expect less in a thin or printed bracket.
- Twelve AKE90-8 plus four AK10-9 would cost about $10,300 and weigh 20.6 kg before drivers. That assumes three joints per limb plus four wheels.
  This design's 20 motors cost $4,330 and weigh 17.8 kg, drivers included.
- Datasheet check: torque constant x current x gear ratio gives about 46 N.m for the AKE90-8 (rated 55) and 15 N.m for the AK10-9 (rated 18).
  It may be a current convention. Bench-test before trusting either figure.

## 3. Where the hands go

The rule "wheel diameter smaller than the closed fist" is backwards for a hand stored in a wheel. If the fist is bigger than the wheel, the fist hits the floor first.

| Option | For | Against |
|---|---|---|
| Swap wheels for hands at a rack | Simple limb | Needs the rack nearby; a load-bearing connector with power and data; it cannot transform anywhere else |
| Hand folded inside the wheel | Best looking | A 95 mm wide palm needs roughly a 145 mm clear circle, so about a 175 mm wheel with nothing in the hub. The motor must move and drive the rim (estimate) |
| **Hand hinged on the wheel axle (chosen)** | Wheel stays on; no rack; wheel load goes through the wheel motor's bearing into the forearm, not through the wrist motor | The wheel stays beside the hand; the hand is only partly covered while driving; the hinge only swings the hand sideways, in the plane of the palm |

In the chosen layout the hand lies in a slot in the forearm while driving, open at the front and bottom like a pocketknife handle. Rotating it 180
degrees puts the fingertips 133 mm past the rim. The slot leaves 3 mm around the hand, and the covers stay at least 3.7 mm from other moving parts
through the stand-up (`robot/clearance.py covers`). The hinge runs between the motor and a second bearing; see [build.md](build.md).

Two things to settle before building it:

- **Manipulation is limited.** There is no wrist bend and no forearm roll. Upper-arm yaw covers some of that, but grasping will need testing in simulation.
- **The motors' own bearings carry the wheels, legs and arms.** RobStride gives no load rating. The loads we need are in [build.md](build.md#6-what-is-still-open).

**What moves the fingers.** Seven Feetech HLS3606M servos sit in the palm: one cable each for the index, middle, ring and little finger, two for bending the thumb, and one that swings the thumb
through a short link. The other six wind their cables on spools of 9 mm radius, so 0.59 N.m of stall torque pulls with up to 66 N in theory; the maker measured about 10 to 12 N at the fingertips. Springs open the fingers.
At 111 rpm the 44 mm of cable from open to fist takes about 0.4 s without load; the simulation draws it slower, in 1 s. We measured the positions in the maker's CAD; `params.py` has them. The rated torque is a quarter of stall, so holding
1 kg by friction alone all day is right at the limit.

The parts list uses the [Aero Hand Open](https://tetheria.github.io/aero-hand-open). Its [licence guide](https://github.com/TetherIA/aero-hand-open/blob/main/LICENSE.md)
allows bought hands inside a commercial product, but making hands or spare parts from its design files is non-commercial only.

## 4. How it stands up

1. **Gather.** All wheels stay down. The rear wheels roll in under the body and the trunk pitches to 42 degrees. The centre of mass stays 40 mm ahead of the rear axle.
2. **Tip.** With the joints locked, the robot rocks back 8.6 degrees until it balances. The front wheels end up 34 mm in the air.
3. **Rise.** The legs extend while the centre of mass is held over the axle.
4. Landing is the reverse: get into the four-wheel pose in the air, find the balance point, lean forward.

Step 2 came from failures. Earlier versions changed pose while the front wheels were landing and fell backward in most test cases.

## 5. Dimensions and joints

| Dimension | Value |
|---|---|
| On four wheels, L x W x H | 703 x 650 x 661 mm, of which 26 mm is the stop button |
| Standing, L x W x H | 618 x 823 x 1,259 mm; shoulders at 1.10 m |
| Trunk, hip axis to shoulder axis | 420 mm |
| Thigh / shank | 300 / 300 mm |
| Upper arm / forearm | 270 / 280 mm, plus the hand reaching 223 mm past the wheel axle |
| Wheel | 180 mm diameter, 45 mm wide |
| Hand envelope, thumb folded across the palm | 198 x 118 x 61 mm, measured on the maker's CAD |
| Mass | 35.9 kg: 17.8 kg of motors from spec sheets, 10.6 kg of metal calculated from the parts with weight-saving pockets, the rest estimated |

One of each joint per side, so 20 motors.

| Joint | Motor | Range, degrees | Stall-continuous rating, N.m | Highest torque: normal mission, N.m | Highest torque: any passing test, N.m | Average (RMS) load in the normal mission, % of rating |
|---|---|---|---|---|---|---|
| Hip roll | RS03 | −25 to 25 | 13 | 8.7 | 13.0 | 39 |
| Hip pitch | RS04 | −115 to 75 | 28.5 | 41.5 | 54.0 | 46 |
| Knee | RS04 | −145 to 5 | 28.5 | 23.1 | 32.6 | 43 |
| Rear wheel | RS06 | continuous | 8 | 6.5 | 15.5 | 14 |
| Shoulder pitch | RS03 | −140 to 100 | 13 | 16.9 | 34.0 | 47 |
| Shoulder roll | RS03 | −20 to 100 | 13 | 9.6 | 11.4 | 34 |
| Upper-arm yaw | RS06 | −90 to 90 | 8 | 6.7 | 7.6 | 31 |
| Elbow | RS03 | −5 to 115 | 13 | 12.6 | 23.3 | 48 |
| Wrist hinge, limited to 8 N.m | RS00 | −10 to 181 | 3.6 | 1.1 | 3.8 | 7 |
| Front wheel | RS06 | continuous | 8 | 0.9 | 1.0 | 3 |

In the normal mission only hip pitch and shoulder pitch go above the stall-continuous rating. Hip pitch does so for 0.35 s in total,
shoulder pitch for 0.1 s. The highest average load in any tuned or random test that passed was 64 % of the rating, at the elbow. For links and brackets, use the
forces in `results/loads.json`, which also cover the hardest runs and every direction.

## 6. Results

Pass criteria were written before the first run and the thresholds were never changed. One measurement was corrected: tilt was first
scored from the controller's own estimate, which an unknown payload biases, and is now scored from the simulator's true value.
One model change also affects the delay cases: delay now applies to commands sent over CAN, while each motor's stiffness loop uses fresh
encoder values, because RobStride drivers run that loop inside the motor.

| Test | Result |
|---|---|
| Normal mission | Pass. Busiest motor (elbow) averages 48 % of its stall-continuous rating; motors average 80 W together, peak 353 W |
| +6.5 kg unknown mass (18 %); 1 kg per hand; friction 0.5 and 0.35 | Pass |
| Shoves of 20 and 30 N.s, and 20 N.s from the front | Pass |
| IMU tilted 1 degree either way; sensor noise with 8 ms delay | Pass |
| All together: +6.5 kg, friction 0.5, noise, 8 ms, 1 degree | Pass |
| Battery almost empty, sagging to 36 V | Pass |
| 2 kg per hand | **Fail**, narrowly: drifts 0.302 m, limit 0.30 m |
| Sensor noise with 15 ms delay | **Fail**: it does not fall, but the wheel motors shake at their limit 1.2 % of the time (limit 1 %) |
| 20 random combinations the controller was never tuned on | Pass, 20 of 20 |

The controller was tuned while watching the first 14 cases, all with one noise seed, so that score alone would flatter it. The 20 random cases
(`robot/holdout.py`) were written afterwards, each with its own seed. They were rerun unchanged after each design change and the controller was not tuned on them. They mix up to 6.5 kg extra mass, up to 1 kg per hand,
friction 0.4 to 0.9, shoves of 10 to 30 N.s, 1 degree of IMU error and 2 to 12 ms delay. That is the same range as the tuned cases, not beyond it.

Breaking points, shoves with sensor noise and three different seeds (`robot/limits.py shoves`): from behind, 30 N.s passes every time, 35 passes two of three, 40 none. From the front 40 passes every time.
**From the side 5 N.s passes every time**, and without noise it survives 6 and falls at 7. Payload between 1.5 and 2 kg per hand. Extra body mass up to 14 kg still passed.
Delay with sensor noise passes up to 14 ms, 15 ms fails and at 20 ms it falls.

Why it falls from behind: the wheels ask for more grip than the floor has, spin, and the robot turns until it can no longer catch itself. Earlier versions of this page said 40 N.s. That robot was perfectly
the same left and right, so it never started to turn; with noise it falls at 40 too. Limiting wheel torque and turn speed was tried and did not fix it yet.

Covers are looks only by default (`cover_wall = 0` in `params.py`). With 1.5 mm walls they add about 1.5 kg. The lighter first version passed the same cases
with and without them; that has not been repeated since the brackets were added.

Size (measured on the lighter first version): at 0.8 scale the hand hits the thigh in every crouch tried. At 1.0 and 1.2 a workable crouch exists within the motor ratings, but the best 1.2 pose
already uses 89 % with the mass held constant, and a real 1.2 robot would be heavier. The current size is the smallest of the three that works.

The tightest static load is the hip in the balanced crouch, at 88 % of its stall rating. It was 102 % until we moved to a crouch that leans the trunk further (42 degrees instead of 30).

### Battery

The tests above have no power limit. Without one, a 40 N.s shove draws more than 3 kW for an instant and the 15 ms delay case 2.5 kW, while the
listed 48 V, 40 A pack gives about 1.9 kW. `robot/supply.py` therefore repeats the hardest cases with every motor cut back together at
1.9 kW and again at 1.4 kW (a 30 A pack). The results are the same as without the limit: shoves up to 35 N.s from behind and 40 from the front pass, 40 from behind and the 15 ms delay case fail.
A sagging battery is one of the 15 cases, as a fixed 36 V. A battery protection circuit switching off is not modelled,
so the motor drivers need a current limit set below the pack's trip point.

## 7. What is not proven

- No RL policy exists. A classical balance controller did all of this on a flat floor. RL is for rough ground, stepping, stairs and recovering from falls.
- Not simulated: a battery voltage that changes with the load, gear backlash, bending links, motor temperature, cables, uneven floor, and gripping anything.
- Driving and turning while upright works in the live simulation, but it is not part of the scored tests. Neither is steering on four wheels, where a hard turn makes the hands touch the thighs.
- Brackets, screws and bearings are designed and pass hand calculations, but no stress analysis (FEA) has been done. [build.md](build.md) lists what is open.
- The controller reads joint angles and the IMU, but the simulated versions are cleaner than real ones.

## 8. Next steps

1. **Buy one rear leg first:** two RS04, one RS03, one RS06 and a USB-CAN adapter, about $1,025. Measure stall torque, heat and delay. This checks the assumptions the whole design rests on.
2. Ask RobStride for the bearing ratings. Then check the parts of that leg in SolidWorks with a stress analysis, using the loads in `results/loads.json`.
3. Train RL on a cloud NVIDIA GPU. The laptop has integrated graphics only. X2-N trained in Isaac Gym on one RTX 4090.
4. Prototype the wrist: one forearm with a wheel, a hinge and a hand.
