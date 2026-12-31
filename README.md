# quadruped_robot

A robot that drives on four wheels, stands up on two, and folds hands out of its front limbs.
Version 0: simulated in MuJoCo and drawn in CAD with real motors, brackets, bearings, screws and electronics. Nothing has been built, and no RL policy has been trained yet.

![standing with hands out](results/web/6_hands.jpg)

![where every motor is](results/web/motors.jpg)

- **Size:** 35.9 kg, 1.26 m standing, 0.65 m wide on four wheels.
- **Motors:** 20 big ones in the joints and wheels, and 7 small ones inside each palm that pull the fingers. All of them can be bought today.
- **Result:** drives, stands, balances, takes a shove, folds the hands out and returns to four wheels. Passes 13 of 15 tuned test cases and 20 of 20 random ones it was not tuned on.
- **Parts:** about $9,400 before tax, shipping and spares, over 40 % of it estimated ([bom.csv](bom.csv)).
- **New here?** Start with [docs/explained.md](docs/explained.md), a 20 minute walk through every part.
- **Would a mechanical, electrical and embedded engineer sign it?** [docs/review.md](docs/review.md): every question, its number, and what is still open.
- **How it is screwed together, and what is still open:** [docs/build.md](docs/build.md).
- **Why it is designed this way:** [docs/research.md](docs/research.md).

## Run it

In PowerShell, from this folder. The environment goes outside OneDrive so it is not synced.

```
python -m venv $HOME\venvs\quadruped
$py = "$HOME\venvs\quadruped\Scripts\python.exe"
& $py -m pip install -r requirements.txt

& $py robot/play.py          # drive it yourself: a window with buttons, sliders and arrow keys
& $py robot/joints.py        # move one joint at a time with sliders, and see the plane it moves in
& $py robot/mission.py       # one full mission with pass/fail scores (about 10 s)
& $py robot/robustness.py    # 15 cases: extra mass, slippery floor, shoves, noise, delay, empty battery (about 1 min)
& $py robot/holdout.py       # 20 random cases the controller was not tuned on (about 1 min)
& $py robot/limits.py        # push each condition until it breaks. The word shoves repeats shoves with sensor noise, three times each
& $py robot/supply.py        # the hardest cases again, with a battery limit
& $py robot/connected.py     # is every part attached, and does every motor sit in its bracket?
& $py robot/assembly.py      # can it be put together step by step? Add the word steps for the instructions
& $py robot/strength.py      # are screws, tubes and bearings strong enough? Add the word loads to measure the forces again
& $py robot/clearance.py     # does anything hit anything during the stand-up? Add ranges, fingers or covers for more
& $py robot/electronics.py   # are wires, plugs, battery and data lines big enough? Add the word measure to run the simulation again
& $py robot/sizing.py 0.8 1.0 1.2    # lift-off pose and robot scale sweep
& $py robot/render.py video  # results/mission.mp4. The word pictures makes the labelled motor pictures
& $py robot/film.py          # results/film.mp4, the film for showing people. The steps are at the top of the file
```

In the `play.py` window: arrow keys drive and turn, and the **Robot** panel has Stand up, Hands out, Close fingers, shoves, floor grip and extra weight.
**Tick "see through: show the motors"** to see every motor inside the moving robot, coloured by model.
Drag with the mouse to look around. To pull on the robot, double-click a part, then hold Ctrl and drag with the right mouse button.

CAD uses the same environment. The last word can be `drive`, `crouch`, `stand`, `parts` or `screws` (does every screw fit?):

```
& $py -m pip install build123d==0.15.0
& $py robot/render.py poses
& $py cad/build_cad.py drive
```

The STEP files in `cad/step` open in SolidWorks.

## Layout

| Path | What it is |
|---|---|
| `robot/params.py` | Every dimension, mass and motor. Change the robot here; the model, CAD and parts list follow. |
| `robot/screws.py` | Every screw: where it goes, how long it is |
| `robot/connected.py`, `assembly.py`, `strength.py`, `clearance.py`, `electronics.py` | The checks that it could be built |
| `robot/planner.py` | How it stands up: poses, balance geometry, holding torques |
| `robot/mission.py` | Physics test with the balance controller, motor limits and pass criteria |
| `robot/skin.py`, `scenery.py` | The covers, the hand's fingers and the home around the robot. Looks only, except that the robot can bump into the furniture |
| `robot/play.py`, `live.py` | The live window |
| `robot/joints.py` | A window with one slider per joint |
| `robot/film.py`, `titles.py` | The film: the runs, the camera and the words |
| `robot/model/robot.xml` | Generated MuJoCo model, the starting point for RL |
| `results/` | Video, stills and test scores |
| `cad/step/` | Three assembled poses and 60 separate parts |
