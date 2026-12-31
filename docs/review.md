# Would four engineers sign this?

We went through the whole robot four times, each time as a different engineer who is allowed to say no. About an 8 minute read.

- **OK** means there is a number behind it, and a script that fails if it stops being true.
- **Fixed** means it was wrong and the design was changed.
- **Open** means paper cannot answer it. Someone has to ask, measure or build.

Nothing has been built yet, so OK means "OK on paper".

## 1. Where the motors are

![where every motor is](../results/web/motors.jpg)

| Motor | How many | Where | Peak / holding torque | Size and weight | Price |
|---|---|---|---|---|---|
| RobStride RS04 | 4 | hips and knees | 120 / 28.5 N.m | 120 x 53 mm, 1.51 kg | $255 |
| RobStride RS03 | 8 | hips sideways, shoulders, elbows | 60 / 13 N.m | 106 x 57 mm, 0.93 kg | $225 |
| RobStride RS06 | 6 | inside the four wheels, upper-arm twist | 36 / 8 N.m | 88 x 51 mm, 0.62 kg | $210 |
| RobStride RS00 | 2 | hinge that swings the hand out | 14 / 3.6 N.m | 57 x 52 mm, 0.31 kg | $125 |
| Feetech HLS3606M | 14 | **in the palms**, 7 per hand | 0.59 / 0.15 N.m | 12 x 23 x 28 mm, 21 g | about $30, included in the hand kit |

All five can be bought today. None of them is imaginary.

![the motors that move the hand](../results/web/hand_motors.jpg)

The hand is a real product, the [Aero Hand Open](https://github.com/TetherIA/aero-hand-open). We measured where its seven motors sit in the maker's own CAD and put them in ours.
Six of them wind a thin cable that curls a finger or the thumb, like a tendon, and springs open it again. The seventh swings the thumb across the palm through a short link.

## 2. The mechanical engineer

| Question | Answer | Verdict |
|---|---|---|
| Do seven motors really fit in the palm? | Yes, with the circuit board, at least 2.4 mm under the surface. Positions come from the maker's CAD | OK |
| Can wires reach a hand that turns 180 degrees? | The hinge pin was hollow, but the hole ended in solid metal. Now it opens to the side, and the wires go on through the plate into the hand's base | Fixed |
| Does the hand's plug fit? | No. The maker's plug is on the back of the wrist, about 11 mm from our forearm. We bring the wires in through the open base and solder them | Fixed |
| Can the thumb open without hitting the robot? | Yes, the nearest part is 21 mm away | OK |
| Can the hand hold 1 kg? | For a moment, about 4 times over. All day, only just: the finger motors are rated for a quarter of their peak. Plan on half a kilo for long carrying, or hang the load on hooked fingers | Open: test it |
| Does any motor work too hard? | Standing still in the half-up crouch needed 102 % of what the hip motor can hold. With a new crouch it is 88 % | Fixed |
| Can it hold an arm straight out? | Not for long. The arm weighs 6 kg with its wheel, and held level it needs 17 N.m at the shoulder, 130 % of what that motor can hold all day. With the elbow bent 90 degrees it is 83 % | **Open: known limit** |
| Are the screws, tubes and bearings strong enough? | 62 checks pass. The weakest bearing has 2.1 times what it needs, the weakest metal part 2.2 times | OK |
| Can it be put together? | 44 steps. Every part goes in and a key reaches every screw | OK |
| Does anything hit anything? | The new crouch brings the folded hand 5 mm past the back of the knee, and the screw heads there stuck out 4 mm. They are now sunk into the plate, and two covers are trimmed. Everything is clear through the stand-up and through the full range of every joint | Fixed |
| Do the electronics fit in the body? | They were one grey box. Now each board has its real or assumed size and its place on a tray | Fixed |
| Can the motors' own bearings carry the legs and wheels? | RobStride publishes no limit | **Open: ask them** |
| Do the parts survive sharp corners, welds and drops? | Hand calculations cannot tell | **Open: stress analysis** |

`python robot/strength.py`, `connected.py`, `assembly.py`, `clearance.py`

## 3. The electrical engineer

The currents come from the simulation: seven hard runs with shoves, extra weight and an empty battery.

| Question | Answer | Verdict |
|---|---|---|
| Where does the hand get its 6 volts? | Nowhere, before. Now a converter (Pololu D42V110F6, 11 A) sits in a box on the forearm. All seven finger motors blocked at once draw 9.1 A. The 11 A is measured at 42 V in open air, so in a closed box with a full battery it can only do that for moments | Fixed. Heat: test it |
| Are the plugs big enough? | A whole leg peaks at 12.3 A through its first plug. The plug takes 30 A for a moment and 15 A all day | OK |
| Can the battery deliver? | The software limits the motors to 1,900 W. With an empty battery that is 47 A for a moment, and the pack gives 40 A all day. The hardest tests give the same pass or fail with that limit | OK |
| What if the battery is almost empty? | Under full load the voltage sags to 36 V and the motors turn slower. The full mission still passes | OK |
| Where does the power go when the robot sits down? | The motors give back up to 209 W. It goes into the battery. If the battery refuses, a brake resistor takes over at 57 V, before the motors shut off at 60 V | OK |
| How long does it run? | On paper about 2 hours driving and 3 hours balancing | OK |
| Can someone stop it? | There was no button in the drawings. Now it is on the back, in reach in both shapes, and opens the main switch (Albright SW60B). The first version of that switch is only rated for 48 V, and our full battery has 54.6 V, so we use the B version | Fixed |
| What happens when you press it while the robot stands? | It falls. Use a rope or frame, and later add a "sit down" button | **Open** |
| Who makes the power board? | It needs a soft start, a fuse per limb and the brake switch. Nobody publishes how big a capacitor each motor has, and the soft start depends on it | **Open: measure one motor** |

`python robot/electronics.py`

## 4. The embedded engineer

| Question | Answer | Verdict |
|---|---|---|
| Do all the messages fit on the motor cables? | No. The simulation sent 1,000 commands a second, which would need 128 % of a leg's cable. Now legs get 500 a second (64 % full) and arms 250 (51 %) | Fixed |
| Does the robot still balance with fewer commands? | Yes. The simulation now uses these real rates in every test | OK |
| How old is the information when the motor acts on it? | We add up 4 ms from sensor to motor, and simulate 4 ms. With sensor noise the robot passes up to 14 ms | OK |
| Who talks to the finger motors? | A small controller (ESP32-S3) in the hand power box. The computer sends it a message 50 times a second on the arm's own cable, so no extra USB cable runs through the arm. The controller that comes in the hand must then be taken off or kept silent | Fixed |
| Are there enough USB ports? | Four ports: two CAN adapters and two cameras. The motion sensor goes on the pin header | Fixed |
| Is the motion sensor fast enough? | The parts list said 200 readings a second. The robot needs 500 | Fixed |
| What happens at power-on? | The big motors know their position. The hand does not: it moves its thumb to find out, and would jam in the slot. So it may get power only when it is out. The converter switches itself on by default, so a small transistor has to hold it off until our controller says so | Fixed on paper |
| What if the computer freezes? | Each motor can stop by itself when messages stop. That setting is off when it ships, so our code has to turn it on | **Open: write and test it** |
| Does the code exist? | The balance program exists in simulation. The code for the real motors and the hand controller does not | **Open** |

`python robot/electronics.py`

## 5. The controls engineer

| Question | Answer | Verdict |
|---|---|---|
| Does it still do the full mission with all these changes? | Yes: drives, stands, balances, takes a shove, opens its hands and gets back down | OK |
| Was the simulated robot too perfect? | Yes. It was exactly the same left and right, so a shove could never make it turn. The real electronics are a little heavier on one side, and now a hard shove makes the wheels spin and the robot turn. From behind it survives 30 N.s every time, not the 40 we used to say. The old version falls at 40 too once sensor noise is on | **Open: teach the wheels not to spin** |
| In how many hard conditions? | 13 of 15. With 2 kg in each hand it drifts 30.2 cm (limit 30). With 15 ms delay the wheels shake 1.2 % of the time (limit 1 %) | OK, with known limits |
| And in ones it was not tuned on? | 20 of 20 random mixes | OK |
| Where does it fall? | Shoved from behind harder than 30 N.s, from the side harder than 5, or with 20 ms of delay. With 2 kg or more in each hand it stays up but rolls further than we allow | **Open** |
| Can it catch a sideways shove by leaning? | No. The sideways hip joint comes before the hip in the chain, so when the body stands up it points straight up. 15 degrees moves the wheel 118 mm sideways on four wheels, but only 17 mm standing. The shoulders have the other order and work in both shapes | **Open: try the hip in that order** |
| Can it steer hard on four wheels? | Not yet. None of the wheels steer, so the tires drag sideways and push the front limbs back. At 0.55 rad/s the 50 mm gap between hand and thigh closes and they touch. At 0.3 rad/s 13 mm is left. The 15 hard tests only drive straight, so they did not show it | **Open: steer gently for now, then hold the shoulders stiffer in a turn** |
| Can the simulated hand grab something? | No. The fingers now move, a little slower than the real motors could, but they are only drawn. Grabbing needs its own simulation | **Open** |

`python robot/robustness.py`, `holdout.py`, `limits.py`, `supply.py`

## 6. What we do with the open ones

1. **Ask RobStride**: how much sideways force and tilting do the bearings take, how big is the input capacitor, how deep are the front threads of the RS04?
2. **Buy one back leg** (about $1,025). It answers strength, heat, delay and the soft start.
3. **Buy one hand** ($314). It answers grip, weight, the cable through the hinge and the thumb in the slot.
4. Then the power board, the real motor code and a simulation of grabbing.

## 7. Where the numbers come from

- RobStride: [manuals, spec sheet and 3D models](https://github.com/RobStride/Product_Information)
- Hand: [design files and guides](https://github.com/TetherIA/aero-hand-open), [documentation](https://tetheria.github.io/aero-hand-open), and the maker's paper (arXiv 2608.28578)
- Finger motor: size, weight, speed, 1.3 A and the continuous rating are from [a seller of the HL-3606](https://aifitlab.com/products/feetech-hl-3606-servo-motor). [Another shop](https://www.switch-science.com/collections/%E3%83%AD%E3%83%9C%E3%83%86%E3%82%A3%E3%82%AF%E3%82%B9/products/9823)
  sells the HLS3606M under the same product code. Check with TetherIA
- Converters: Pololu [D42V110F6](https://www.pololu.com/product/5673) and [D42V55F12](https://www.pololu.com/product/5577)
- Main switch: [Albright SW60 data sheet](https://albright.nt-rt.ru/images/manuals/SW60.pdf)
- Plug ratings: from sellers, for example [this one](https://bto.pl/en/pakiety-akumulatorow/komponenty-do-pakietow/zlacza-wtyczki-gniazda/657,amass-xt30-f-2-2-female-connector). We found no data sheet from the maker
- Our own assumptions: the battery's inner resistance (0.13 ohm), 1 W per idle motor, 33 W for the computer and cameras, short peaks 25 % above the battery's rating, and the sizes of the power board and the CAN adapters
