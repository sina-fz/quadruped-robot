# The robot, explained part by part

About a 20 minute read. It covers what every part does, why it is there, and what the simulation did and did not show.
Exact numbers and sources are in [research.md](research.md). How the parts are screwed together is in [build.md](build.md).
What a mechanical, an electrical, an embedded and a controls engineer would say about it is in [review.md](review.md).

## 1. The idea in one minute

The robot drives on four wheels like a small cart. To become a humanoid, it rolls its back wheels under its body, tips back until it balances
on them, and stretches its legs. The front limbs are now off the ground, so they become arms. Each hand was folded along the forearm the whole
time, in a slot like a pocketknife blade. It swings out past the wheel, and the robot has hands.

| Driving | Halfway up | Standing, hands out |
|---|---|---|
| ![driving](../results/web/1_drive.jpg) | ![rising](../results/web/4_rise.jpg) | ![hands out](../results/web/6_hands.jpg) |

In the pictures, white is covers, silver is the real metal with its screws, black is motors and tyres, and orange is trim and fingertips. The covers are there for looks: the physics uses
simple boxes and cylinders hidden underneath.

It is 1.26 m tall standing, about 70 x 65 x 66 cm on four wheels, and about 36 kg. It has 20 big motors, and 7 small ones inside each palm:

![where every motor is](../results/web/motors.jpg)

Red is the strongest motor and purple the weakest of the big ones. Yellow is the finger motors. In the live window, the box "see through: show the motors" gives you this view while the robot moves.

**Right now it exists only as a simulation and CAD.** Nothing has been built.

## 2. Six words that make the rest easy

- **Torque (N.m):** twisting strength. Holding a 1 kg bottle at the end of a straight 1 m arm takes about 10 N.m at the shoulder.
- **Peak and stall rating:** a motor can give its peak torque only for a moment, usually a few seconds, before it overheats. The stall rating is what it can give while
  holding still for a long time. An RS03 is sold as 60 N.m, but its stall rating is 13. We size joints by the small number.
- **Joint:** one motor turning one hinge. A shoulder that moves in three directions needs three joints, so three motors.
- **Pitch, roll, yaw:** pitch swings a limb forward and back. Roll swings it out to the side. Yaw twists it along its length.
- **Centre of mass:** the robot's balance point. If it is not above the wheels or feet, the robot is falling.
- **IMU:** a small chip that senses tilt and rotation, like your inner ear.

## 3. The body

The body is a 42 cm long box between the hips and the shoulders. When the robot stands, the box is upright and the belly becomes the chest.

| Part | What it does |
|---|---|
| Frame | One welded part: an open channel with plates at both ends. It carries the load between legs and arms, and the battery and electronics sit inside |
| Hatch | The screwed lid on the belly, so the battery and computer can come out |
| Shoulder block | The hollow block between the two shoulder motors |
| Hip blocks | Two small blocks that hold the front hip bearings. They come off, because otherwise the hips could not be put in |
| Covers | Smooth white shells over the body, arms and legs. About 1.5 kg if printed 1.5 mm thick. Not in the CAD yet, and not in the 36 kg |
| Battery | 48 V, 2.9 kg. It sits near the hips to keep the weight low when standing |
| Electronics tray | One aluminium plate behind the battery. Under it is the computer, which runs the balance program. On top are the main switch, the power board with a fuse for each limb, and the two CAN adapters. CAN is the cable network that lets the computer talk to all the motors on a few wires |
| Motion sensor | A small chip, screwed to the frame, that feels tilt and turning |
| Stop button | On the back, where you can reach it in both shapes. It cuts the power to all motors |
| Wiring | The loom along the spine |
| Sensor head | Cameras. One faces forward when driving and the other faces forward when standing, because the body turns 90 degrees in between |

The tray also has a **brake resistor**. When the robot lowers itself, gravity pushes the motors backward and they act
like generators. That energy has to go somewhere, or the voltage jumps and damages the electronics.

## 4. The legs (the two rear limbs)

From the top down, each leg has four motors:

| Joint | Motor | Its job |
|---|---|---|
| Hip roll | RS03 | On four wheels it moves the leg sideways. Standing, the body has turned upright and this joint turned with it, so it twists the leg instead (like pointing your toes in or out) |
| Hip pitch | RS04 | Swings the whole leg. **This is the hardest-working joint**, because it holds up the body while the robot is crouched |
| Knee | RS04 | Bends and straightens the leg |
| Rear wheel | RS06 | Drives, and does all the balancing when standing |

The structure around them:

- **Hip bracket:** joins the hip roll motor to the hip pitch motor. Its front end is a pin in a ball bearing, so the motor does not carry the whole leg by itself.
- **Thigh, 30 cm:** one tube on the outside only. An earlier two-sided version hit the hip motor when the robot stood up.
- **Knee arm and shin, 30 cm:** the lower leg.
- **Rear hub motor and wheel:** the wheel is 18 cm across and wraps around its motor.

The two strongest motors are here because the legs carry everything once the robot is up.

## 5. The arms (the two front limbs)

These are legs while driving and arms while standing. Each has six motors:

| Joint | Motor | Its job |
|---|---|---|
| Shoulder pitch | RS03 | Swings the arm forward and back |
| Shoulder roll | RS03 | Lifts the arm out to the side |
| Upper-arm yaw | RS06 | Twists the arm so the elbow can point different ways |
| Elbow | RS03 | Bends the arm |
| Wrist hinge | RS00 | Folds the hand in for driving and swings it out for use |
| Front wheel | RS06 | Helps drive on four wheels. It does almost nothing when standing |

The structure is a shoulder bracket, a 27 cm upper arm, an elbow plate and a 28 cm forearm. At its end is a 5 mm **wall** with the wrist motor bolted to one side
and the wheel's motor to the other. Bumps from the floor go through the wall into the forearm and skip the small wrist motor.

All these motors are RobStride. Each one has the motor, gearbox, driver electronics and two position sensors in one case, so it needs only power
and a data cable. The other motor we looked at, the CubeMars AKE90-8, is stronger, but you have to buy the driver and sensor separately.

## 6. The wheel and hand trick

The first ideas were to take the wheel off and put a hand on, or to hide the hand inside the wheel.

- **Swapping** needs a rack nearby, plus a connector that carries weight, power and data. The robot could transform only next to the rack.
- **Hiding the hand in the wheel** needs a wheel bigger than the fist, with an empty middle. Then the motor has nowhere to go.

So the hand sits **beside** the wheel and hinges on the same axle. For driving, it folds up into a slot in the forearm. For standing, it turns 180 degrees
and the fingertips end up 13 cm past the edge of the tyre. One small motor does the whole change.

The hand is held on both sides, like a pocketknife blade: the motor on one side, a ball bearing on the other, and a metal arm between them that the
hand is screwed to.

What this costs us:

- The wheel is always next to the hand, which will get in the way near walls and tables.
- The front and bottom of the slot are open, because that is where the hand swings out. So the hand is only partly protected while driving.
- The hinge only swings the hand sideways. There is no wrist bend, so some grabs will be awkward.

## 7. The hand

The plan uses the **Aero Hand Open**, a 3D-printed hand sold as a $314 kit. It has 16 finger joints but only 7 motors. Thin cables act
like tendons: a motor pulls a cable and the whole finger curls. That keeps it at about 390 g, which matters because it sits at the very end of the
arm. Because the cables give a little, the fingers wrap around an object and you do not have to control each joint exactly.

**Where are the motors? Inside the palm.**

![the motors that move the hand](../results/web/hand_motors.jpg)

- They are seven small servos, **Feetech HLS3606M**. Each is about the size of a thumb tip (12 x 23 x 28 mm), weighs 21 g and costs about $30. They come with the kit.
- Four of them pull one finger each. Two bend the thumb, and one swings the thumb across the palm.
- Six of the motors wind a thin cable onto a spool of 9 mm radius (the seventh swings the thumb across the palm through a short link). The cable runs through the finger and curls it, just like the tendons in your own forearm. When the motor lets go,
  small springs open the finger again. Opening or closing takes about a second.
- The tip of each finger presses with about 10 N, the weight of a 1 kg bottle.
- The motor that swings the whole hand out is a different one: the purple RS00 at the hinge.

**How power gets there.** The finger motors need 6 volts and the battery gives 48. So a small box on the forearm turns 48 V into 6 V, and also passes on the computer's
commands. Three wires leave that box, go around the slot, through the hollow hinge pin, and into the open base of the hand. The pin only twists the wires. It never bends them back and forth.

**One rule for the software:** the hand moves its thumb out by itself every time it gets power. If that happened inside the slot, the thumb would jam. So the box switches the hand on only when it is out, and off
only when the thumb is folded again.

**Attaching a fingered hand is not the hard part.** It has four screw holes at its base and gets its own metal plate. The hard parts are building it, keeping
the cables at the right tension, and teaching the robot to grab with it.

A **two-finger gripper** has one motor: open or close. It is cheaper, tougher and much easier to program, and it can still pick up most boxes,
bottles and handles. It cannot use tools or look like a human hand.

Both can use the same bolt pattern, so the choice is not permanent. A good order is a gripper first to get the arms working, then the fingered hand.

## 8. How it stands up

There is no jump and no sudden throw. It takes 6.3 seconds.

1. **Gather (2.5 s).** All four wheels stay on the floor. The back wheels roll in under the body while the body tilts up 42 degrees. The balance
   point stays 4 cm in front of the back axle, so the robot cannot fall backward yet.
2. **Tip (0.8 s).** Every joint locks. The whole robot rocks back 8.6 degrees, like leaning back on a chair, until it balances. The front wheels
   are now 3.4 cm off the floor.
3. **Rise (3 s).** The legs stretch while the program keeps the balance point right above the back axle.
4. **Hands out.** The hinges turn the hands out, then the thumbs and fingers open.

Going back down is the same thing in reverse. This order came from failures: earlier versions moved the joints while the front wheels were landing,
and most of the tests fell backward.

## 9. How it balances

Hold a broom upright on your palm. When it leans, you move your hand under it. The robot does the same with its back wheels.

Five hundred times a second, the program:

1. reads the tilt from the IMU and the joint angles from the motors,
2. works out where the balance point is,
3. rolls the wheels to stay under it.

Why not faster? Every command has to travel down the motor cable, and at a thousand times a second the messages would not fit. Each motor also has a fast loop of its own inside.

The method is called **LQR**. It is ordinary maths, not AI. It is a good starting point because you can see why it does what it does.

The robot is balancing the whole time it stands. If the power dies, it falls. The first real tests need a rope or frame holding it.

**Reinforcement learning (RL)** comes later. There, the robot practises millions of times in simulation and learns its own reactions. We need it for
things that are hard to write by hand, such as rough ground, stairs and getting up after a fall.

## 10. What the simulation did

The simulator is MuJoCo, a physics engine used a lot in robotics. One test run is a full mission: drive, stand, balance for 10 seconds, fold the
hands out, get shoved, put the hands away, and return to four wheels. The video is [mission.mp4](../results/mission.mp4).
A longer film that also shows every motor and joint is [film.mp4](../results/film.mp4).

**What is realistic in it:** gravity, floor grip, parts hitting each other, each motor's real torque limit at each speed, friction in the joints,
sensor noise and a delay on the commands. The robot floats free. Nothing holds it up.

**What is missing:** parts that bend, looseness in the gears, heat, cables, rough floors, and gripping. The fingers move in the picture, but they are only drawn: they cannot hold anything yet.

| Test | Result |
|---|---|
| 15 conditions, such as extra weight, a slippery floor, shoves, delay and an empty battery | 13 pass. With 2 kg in each hand it drifts just past the 30 cm limit (30.2). With a 15 ms delay it stays up, but the wheels shake |
| 20 random mixes it had never seen | 20 pass |
| Hardest shove from the front or back | Survives 30 N.s from behind every time, like a 30 kg child bumping into it at 1 m/s and stopping. At 35 it survives two times out of three, at 40 it falls. From the front it survives 40 |
| Hardest shove from the side | **Survives 5 N.s, falls at 7.** Its weakest point so far. The wheels can only roll forward and back |
| Longest command delay it passes | 14 thousandths of a second |
| Motor load in the normal mission | The busiest one, the elbow, averages 48 % of its stall rating |

So the shape can work, and these motors are strong enough on paper. It does not show that a real robot will behave the same way.

**One old number was too good.** We used to say it survives 40 N.s from behind. The simulated robot was perfectly the same left and right, so it could never start to turn. Now the real
electronics sit inside, one side is a little heavier, and during a hard shove the wheels spin, the robot turns, and it falls. The old version falls too once you add sensor noise.
No real robot is perfectly even, so the new number is the honest one. Teaching the wheels not to spin is a good first experiment.

**One number got better.** Holding still in the half-up crouch used to take 102 % of what the hip motor can hold for long. With a new crouch it takes 88 %.

Two smaller findings from driving it live:

- **Turning on four wheels is weak.** None of the wheels steer, so it has to skid around a corner, and it turns less than asked. In a hard turn
  the dragging tires push the front limbs back until the hands touch the thighs, so steer gently. Standing on two wheels, it turns easily on the spot.
- **The covers can carry their real weight.** The first version passed the same tests with about 1.5 kg of covers added. This has not been repeated with the new brackets.

To drive it yourself, run `robot/play.py` as shown in the [README](../README.md).

## 11. The CAD, and whether it can be built

The files in `cad/step` are the whole robot in three poses, plus 60 separate parts, including the seven motors of the hand and the electronics boards. STEP is a format nearly every CAD program opens.

The metal parts have their real screw holes, bearing seats and openings for motors and plugs. The motors are simple shapes with the right outside size.
Six checks look at whether this could be built:

- every part is held by something, and no plate rubs on a motor,
- the robot can be put together in 44 steps, with a key reaching every screw,
- the screws, tubes and bearings have at least the strength margin we asked for,
- nothing hits anything while it moves,
- the wires, plugs, battery and data lines can carry what the simulation asks for,
- every screw fits its hole in the CAD.

They found real mistakes. In the first version the hand was joined to nothing. Later ones had a hip that could not be put in, a battery that could not come out,
plates that would have rubbed on the motors, and a hand with no power and no way in for its wires. [review.md](review.md) has the full list.

This is **not ready to send to a machine shop**. The strength numbers are hand calculations, the main cables are not laid out, the power board is not drawn, and RobStride has to answer
a few questions first. The full list is at the end of [build.md](build.md).

A single file, `robot/params.py`, holds every length, weight, motor and screw joint. Change a number there and the simulation, CAD and parts list can all be
regenerated to match, and the checks tell you what the change broke.

## 12. What each file does

| File | In plain words |
|---|---|
| `robot/params.py` | All the sizes, weights and motors |
| `robot/mjcf.py` | Turns those numbers into a robot the simulator can load |
| `robot/planner.py` | Works out the poses for standing up |
| `robot/mission.py` | Runs the full mission with the balance program and scores it |
| `robot/robustness.py`, `holdout.py`, `limits.py`, `supply.py` | The tests: 15 conditions, 20 random mixes, breaking points, and a weak battery |
| `robot/clearance.py` | Checks that parts do not hit each other while they move |
| `robot/connected.py` | Checks that every part is really attached |
| `robot/assembly.py` | Checks that the robot can be put together, step by step |
| `robot/strength.py` | Checks that screws, tubes and bearings are strong enough |
| `robot/electronics.py` | Checks that plugs, wires, battery, converters and data lines are big enough |
| `robot/screws.py`, `shapes.py` | Where every screw is and how long, and a helper for the checks |
| `robot/sizing.py` | Tries smaller and bigger robots |
| `robot/play.py`, `live.py` | The live window: drive, stand and shove the robot yourself |
| `robot/joints.py` | A window with one slider per joint, to learn what each one does |
| `robot/skin.py`, `scenery.py` | The covers, the moving fingers and the home around the robot. Looks only, except that the robot can bump into the furniture |
| `robot/render.py` | Makes the video and pictures |
| `robot/bom.py` | Writes the parts list, `bom.csv` |
| `cad/build_cad.py` | Makes the CAD files |

## 13. What it costs

The current plan is about $9,400. The 20 motors are $4,330 of that, almost half. The 37 metal parts are the biggest guess: $60 each, or $2,220, until a
machine shop gives a price.

**A slightly smaller robot would not be much cheaper.** Motor prices barely follow strength: the RS06 is $210, and the RS04 is $255 with more
than three times the peak torque. Money is saved by using **fewer** motors.

## 14. Ideas we looked at that are not in the plan

### A cheaper version, about $4,200 to $4,900

It removes six motors and changes four:

- **No hip roll.** The legs cannot move sideways on four wheels, or twist when standing.
- **No upper-arm twist.** The arms reach fewer places.
- **No motors in the front wheels.** They roll freely, and the back wheels do the driving.
- **Lighter motors in the shoulder roll and elbow** (RS02 and the newer RS10P).

| | Plan | Budget version | What changes |
|---|---|---|---|
| 14 motors in place of 20 | $4,330 | $2,828 | listed prices |
| Hands | $628 | $120 | two printed grippers with one small servo each |
| Hand power boxes | $160 | $30 | one small converter per gripper |
| Computer | $249 | $160 | Raspberry Pi 5 class |
| Cameras and IMU | $530 | $80 | one USB camera, no depth camera |
| CAN adapters | $160 | $70 | basic ones |
| Battery | $250 | $150 | standard 48 V e-bike pack, 30 A |
| Power safety | $320 | $180 | not a place to save much |
| Wheels | $120 | $80 |  |
| Metal parts and shell | $2,370 | $350 to $1,000 | printed at home, plus cut aluminium plates. Not drawn yet, so a rough guess |
| Bearings, screws and wiring | $305 | $180 |  |
| **Total** | **$9,423** | **about $4,200 to $4,900** | before tax and shipping; everything but the motors is an estimate |

We tested this version on a separate copy of the first simulation, before the real brackets, with the balance program not retuned at all. It came out at 27 kg and still did the
full mission. It passed 12 of the 14 conditions and 17 of the 20 random mixes. All four falls were shoves on a slippery floor. The other miss was
the 2 kg hand load, which the full version misses too.

Two more ways to save:

- **Buy from China.** RobStride's own price sheet is about a third cheaper than the US shop. That would be about $1,900 for these 14 motors, before
  freight and import duty, if they will sell to us at that price.
- **Build in stages.** One leg is about $1,025 with the adapter. Two legs without hip roll need $1,440 of motors and could already balance as a two-wheeled robot. The arms
  come after that, and nothing bought early is wasted.

If fingers matter more than cost, two printed [Amazing Hands](https://github.com/pollen-robotics/AmazingHand) cost under about $200 each in parts. They have
four fingers, 8 small motors and no cables.

### Wheels that lie flat and become feet

One extra motor at each ankle would turn the wheel 90 degrees so that its flat side sits on the floor. This works in real life:
[X2-N](https://arxiv.org/abs/2604.21541), a 30.7 kg humanoid, changes its wheels into feet this way, using its ankle roll joint.

We ran a quick simulation of our robot standing on its 18 cm wheels laid flat, with every joint held stiff and no stepping:

| | Balancing on the wheel edges | Standing on flat wheels |
|---|---|---|
| Standing still | Must balance all the time | Stable by itself while the joints hold |
| Shove from behind | Survives 35 N.s | Survives 6, falls at 8 |
| Shove from the side | Survives 6, falls at 7 | Survives 20, falls at 24 |

These shoves are without sensor noise, and the flat-wheel column was measured on an earlier, lighter version. Each one wins somewhere. From behind, a wheel can roll under the fall and a foot cannot. From the side, a wheel cannot roll, and the flat disc
holds much better. A person takes a step to catch themselves, so for bigger shoves this robot would have to learn to step too.

Feet are worth it for working in one spot with both hands, and later for stairs. Real walking also needs a second ankle motor, for pitch. That
makes about four extra motors, or roughly $600 to $850, plus weight at the end of the legs. A simple first step is to leave room for an ankle motor when
the lower leg is designed.

## 15. What could still go wrong

1. **Shoves.** Standing, it falls at 7 N.s from the side and at 35 to 40 from behind. Standing, no hip joint can lean the robot sideways or widen its stance, because the hip roll joint points straight up then. Putting the hip roll after the hip pitch, as the shoulders already do, would fix that and is the first change to look at.
2. **Strength.** Hand calculations pass, but no stress analysis has been done.
3. **Heat.** The motor ratings were measured on a big metal plate. In a thin printed bracket they will be lower.
4. **The bearings inside the motors.** Legs, arms and wheels hang on them, and RobStride gives no load rating. This is the first thing to ask.
5. **Weight.** The motors are 17.8 kg from the data sheets. The other 18 kg is calculated or estimated. It grew by about 3 kg once the parts became real, and
   parts made without weight-saving pockets would add about 2.8 kg more.
6. **Delay.** The balance gets shaky above 14 ms, so the control code has to be fast.

That is why the first purchase should be **one rear leg**: two RS04, one RS03, one RS06 and a CAN adapter, for about $1,025. It tests strength, heat
and delay before the rest is ordered.

## 16. Check yourself

If you can answer these without looking, you understand the robot.

1. Why do we size a joint by the stall rating and not the peak?
2. Which joint works hardest, and in which pose?
3. Why does the robot rock back with its joints locked before it stretches its legs?
4. Why does wheel load skip the wrist motor, and what holds the other side of the hand?
5. Why does using fewer motors save more money than using weaker ones?
6. Why do wheels beat flat feet against a shove from behind, but lose from the side?
