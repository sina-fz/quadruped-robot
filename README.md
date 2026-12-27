# quadruped_robot

A robot that drives on four wheels, stands up on two, and folds hands out of its front limbs.
Version 0: simulated in MuJoCo and drawn in CAD with real brackets, bearings and screws. Nothing has been built, and no RL policy has been trained yet.

![standing with hands out](results/web/6_hands.jpg)

- **Size:** 35.8 kg, 1.26 m standing, 0.65 m wide on four wheels, 20 motors plus hands.
- **Result:** drives, stands, balances, takes a shove, folds the hands out and returns to four wheels. Passes 12 of 14 tuned test cases and 20 of 20 random ones it was not tuned on.
- **Parts:** about $9,100 before tax, shipping and spares, over 40 % of it estimated ([bom.csv](bom.csv)).
- **New here?** Start with [docs/explained.md](docs/explained.md), a 20 minute walk through every part.
- **How it is screwed together, and what is still open:** [docs/build.md](docs/build.md).
- **Why it is designed this way:** [docs/research.md](docs/research.md).

## Run it

In PowerShell, from this folder. The environment goes outside OneDrive so it is not synced.

```
python -m venv $HOME\venvs\quadruped
$py = "$HOME\venvs\quadruped\Scripts\python.exe"
& $py -m pip install -r requirements.txt

& $py robot/play.py          # drive it yourself: a window with buttons, sliders and arrow keys
& $py robot/mission.py       # one full mission with pass/fail scores (about 10 s)
& $py robot/robustness.py    # 14 cases: extra mass, slippery floor, shoves, noise, delay (about 1 min)
& $py robot/holdout.py       # 20 random cases the controller was not tuned on (about 1 min)
& $py robot/limits.py        # push each condition until it breaks
& $py robot/supply.py        # the hardest cases again, with a battery limit
& $py robot/connected.py     # is every part attached, and does every motor sit in its bracket?
& $py robot/assembly.py      # can it be put together step by step? Add the word steps for the instructions
& $py robot/strength.py      # are screws, tubes and bearings strong enough? Add the word loads to measure the forces again
& $py robot/clearance.py     # does anything hit anything during the stand-up? Add ranges for every joint, covers for the covers
& $py robot/sizing.py 0.8 1.0 1.2    # lift-off pose and robot scale sweep
& $py robot/render.py video  # results/mission.mp4
```

In the `play.py` window: arrow keys drive and turn, and the **Robot** panel has Stand up, Hands out, shoves, floor grip and extra weight.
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
| `robot/connected.py`, `assembly.py`, `strength.py`, `clearance.py` | The checks that it could be built |
| `robot/planner.py` | How it stands up: poses, balance geometry, holding torques |
| `robot/mission.py` | Physics test with the balance controller, motor limits and pass criteria |
| `robot/skin.py`, `scenery.py` | The covers and the home around the robot. Looks only, except that the robot can bump into the furniture |
| `robot/play.py`, `live.py` | The live window |
| `robot/model/robot.xml` | Generated MuJoCo model, the starting point for RL |
| `results/` | Video, stills and test scores |
| `cad/step/` | Three assembled poses and 40 separate parts |
