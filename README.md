# Project Vaucanson RSR

"Project Vaucanson RSR" is a working name and is not final.

Real-to-sim-to-real (RSR) for low-cost robot arms: calibrate your arm, then measure how far the simulation can
be trusted. Named after Jacques de Vaucanson, the 18th-century engineer whose machines imitated real life.

Today it is a manipulation stack for the [PAROL6](https://github.com/Source-Robotics/PAROL6-Desktop-robot-arm) 6-DOF desktop arm with the
MSG gripper and its gripper camera: a MuJoCo simulation, an eval harness, a scripted pick-and-place baseline, a
scene pipeline that turns a phone scan of the desk into a sim scene, a touch-point calibration solver and the
first piece of perception (an external camera finding its own pose from the chess board). Piece perception and
learned policies come later, measured against the baseline on the same seeds.

Everything here is developed and measured in simulation. The only code that can command the real arm is the
unexecuted bring-up draft in `hardware/`, which nothing else imports and only Eddie runs.

## Where this is going

The aim is an all-in-one real-to-sim-to-real platform for low-cost robot arms, built around the part that
usually gets skipped: calibrating your actual arm and measuring how far the simulation can be trusted.

One flow, five stages, each usable on its own:

| Stage | What it does | Built here or integrated |
|---|---|---|
| `calibrate` | Per-arm wizard: joint check against the sim, camera mount, backlash per joint, friction | Built here. Core |
| `scan` | Phone scan of the desk as the scene backdrop; small objects use known geometry | Integrated (scan apps) plus the converter here |
| `solve` | Get a controller for the task: scripted, an AI agent exploring in sim, or a learned policy | Integrated ([RAX fork](https://github.com/EddieSemenov/rax), LeRobot) |
| `evaluate` | The same controllers run in sim and on the real arm, trial by trial | Built here. Core |
| `report` | Whether sim ranks the controllers in the real order, and the gap per task, with confidence intervals | Built here. Core |

Build order: real chess trials on the PAROL6, the calibration wizard, the paired sim/real evaluation, then the
SO-101, then the scan, agent and cloud stages. Nothing has run on the real arm yet: its electronics are still
being built. `hardware/` holds a first draft of the bring-up scripts, written without the arm and never
executed. Until the arm moves, the work is whatever makes the first real trials go faster (see "What is next").

![The simulated arm at the left end of the desk with the chess board in front of it, and a lamp, plant and model rocket on the shelf beside it](docs/images/desk_v0_overview.png)

*The `desk_v0` scene. The desk size is from the product listing; the arm sits where Eddie described it (back
flush with the left edge, 33 cm from the back edge), not yet tape-measured. The lamp, plant,
rocket and the loose items on the desk are stand-ins from asset libraries at placeholder positions. The wall
colour, the wood floor and the desk legs are for looks and are not measured.*

![An external camera's view of the chess board with the arm above it; the detected grid corners are marked and labelled](docs/images/board_corners.png)

*An external camera working out where it is from the board alone (`check_board_pose`, dev seed 3). Red dots are
the grid corners it found, with their rank and file; yellow rings are where the solved camera pose puts all 49.
Corners under a pawn, the gripper or a shadow edge are left out. Sim only; no real image yet.*

## What works today

All of it in simulation, with numbers from the `dev` seeds (20 episodes unless said otherwise).

- A pawn is picked up and placed on a named square of an 8x8 board by a scripted policy that is given true
  poses: 20/20, median placement error 0.4 mm. This is the baseline everything else is compared with.
- The same policy made worse on purpose, to see what it tolerates. Pose noise: 95% at 2 mm, 80% at 3 mm, 60% at
  4 mm, so perception has to be good to about 2 mm. Hidden joint-zero errors: 20/20 at 0.5 degrees, 18/20 at
  1 degree, 8/20 at 2. No perception at all (board from calibration, pawn assumed on its square): 14/20.
- Every command goes through a safety filter: joint position, velocity and acceleration limits, and an optional
  keep-out that brakes before the arm comes too close to the desk or what stands on it.
- The desk exists as a scene three ways: boxes from measurements (`desk_v0`), a phone LiDAR scan converted to
  collision shapes plus a coloured mesh, and the same scan with everything standing on the desk removed. Two
  scan apps have been tried on the real desk. The scans and the scenes made from them stay out of the
  repository (tens of megabytes each); pictures rendered from them are shown here.
- An external camera works out where it is from the board's grid corners alone, no printed markers: a pose in
  40 of 40 pictures, 0.10 mm median error on the board. It returns nothing when it cannot answer safely.
- The sim arm can be drawn over a camera picture and scored by overlap, which shows a 1 degree joint error or a
  camera 10 mm out of place.
- A calibration solver fits the arm's base pose, tip offset and joint offsets from touch points. On generated
  data with 0.5 mm noise, 12 touches predict the tip to 0.4 mm at the median.
- Two eval runs can be compared on matched seeds with a bootstrap interval. The comparison refuses runs whose
  configs or simulator version differ.
- A policy can be recorded as test vectors and checked later. The loop that will drive the real arm refuses a
  policy that does not reproduce them, and it is tested against the simulator.
- The pawn is one profile: the sim's collision shape, the mesh in renders and the printable STL all come from it.

![The pawn's profile: 14 mm base, 40 mm tall, collar and head both 11 mm across](docs/images/pawn_profile.svg)

Not there yet: finding the pieces in a camera image, anything on the real arm, learned policies, and a report
that sets real trials beside sim runs.

![The sim arm and chess board standing on the scanned desk, with the real room's clutter, shelves and wall around it](docs/images/desk_scan_overview.jpg)

*The real desk in sim: an iPad LiDAR scan (Scaniverse) turned into a scene by `scan2sim`. The white arm and
the board are simulated; everything else is the scan. The scanned arm is cut out and the sim arm stands in its
place. The brown patches on the desk top are the flat fill under gaps in the scan. Seen from the front, a
little closer than the `desk_v0` picture above.*

![The same scene with the bag, boxes and loose items gone from the desk top](docs/images/desk_clear_overview.jpg)

*The same scan with `--clear-desk`: what stood on the desk top is removed from collision and from the picture,
and the gaps are filled with a flat desk colour. The cutting mat stays because it lies flat. The wall behind
the removed pile was never scanned, so the simulator's blue floor shows through there. Both scenes pass the S2 and S1 checks,
20/20 on the dev seeds.*

## Status

| Milestone | What it is | State |
|---|---|---|
| M0 | The vendored PAROL6 model loads and is stable | Done |
| M1 | Eval harness and scripted baseline | Done: 20/20 on the dev seeds, median placement error 0.4 mm |
| S1 | The desk as a static scene | Done. Desk size from the product listing, arm position as described, neither tape-measured |
| S2 | Phone scan to scene | Passes on one real scan of the desk (Scaniverse, 2026-12-13), in colour, with an option that clears the desk top. A second app (Polycam) gives a desk 44 to 49 mm too small, not explained. Scans and scan scenes stay out of the repository; pictures of them are in `docs/images/` |
| S3 | Keep-out in the safety layer | Done, on the tape-box desk with the arm where it was described; off by default. It tests the command, not where the arm is, and relies on a 20 mm desk margin (5 mm for the fingers) to cover a lagging arm |
| P1 | External camera finds its own pose from the board's grid corners | Done in sim: 40/40 dev pictures, error on the board 0.10 mm median, 0.41 mm worst; camera position 0.50 mm median. Tuned on the dev seeds; heldout not run; no real image yet |
| M2 | Perception from the gripper camera | Not started. Target: about 2 mm position error (it was 3 mm on the earlier 6x6 board). Camera geometry and an arm overlay (sim arm drawn over a camera image, scored by overlap) are in place |
| M3 | Closed loop on perception, held-out seeds | Not started |
| M4 | Hardware trials | Not started. Bring-up scripts and a trial runner drafted in `hardware/`, never executed. The loop the runner uses (`eval/live.py`) is tested in sim. A no-perception baseline (`scripted-blind`) scores 14/20 on the dev seeds. Run by Eddie only |
| C1 | Calibration from touch points: base pose, tip offset, joint offsets | Solver done on generated data (tip predicted to 0.4 mm median from 12 touches with 0.5 mm noise). No real log yet |
| A1 | The arm's own errors in sim: joint offsets, backlash, rounded readings, delay | Done on guessed numbers. Baseline holds 20/20 up to 0.5 degrees of hidden joint offset, 18/20 at 1 degree, 8/20 at 2 degrees |
| M5 | Learned (VLA) policies side by side | Not started |
| S4, S5 | Camera realism, real-to-sim camera check | Waiting on M2 and on a real photo |
| R1 | RAX agent exploration in sim, in a separate repository | Backend done (`parol6_sim` in EddieSemenov/rax); first agent session next |
| R2 | RAX on the real arm | Not started. After M4 prep |

`PLAN.md` has the full plan, the pass criteria and the measured results for each finished milestone. Numbers
there dated before 2026-12-13 are for the earlier 6x6 board with 28 mm squares.

## What is next

In sim, in this order:

1. Score camera placements: how often the arm hides the board or the pawn from a given mount, and how many
   pixels a square gets. This also answers whether a second external camera earns its place. The supported
   setup is two fixed external cameras plus the gripper camera.
2. The real-trial report: read the logs the live loop writes and set success rate and failure labels beside
   the sim runs, with intervals. It is the biggest gap in the eval.
3. More from the desk scan: a tabletop texture taken as the median of many frames, which removes the arm and
   loose objects; the keep-out check against the scanned scene; the unexplained Polycam desk size.
4. Compare ways of rebuilding the desk, scored the same way: measured boxes, LiDAR mesh, Gaussian splat and
   perhaps photogrammetry. The splat needs a GPU and new packages.
5. Partial-progress scores (reached, grasped, lifted, placed), and more tasks and episodes. 20 episodes cannot
   tell 90% from 100%.

On the arm, once its electronics are finished (Eddie only, order in `hardware/README.md`):

1. Joint check against the sim, then homing repeatability, backlash and delay, which replace the guessed
   numbers in `configs/actuator_profiles.json`.
2. Touch points and the calibration fit. Pass: tip error at 10 board points halves and is 3 mm or less at the
   median.
3. 50 logged chess trials on randomised squares, at least 80% success, every failure labelled.

After that: the calibration wizard, the paired sim/real evaluation with at least four controller variants,
then the SO-101.

Needed from Eddie before some of this can move: tape measurements of the desk and the arm's base position and
yaw (`configs/room.json` holds described values), photos from three or four places a camera could be mounted,
and a printed board with 21 mm squares and a printed pawn.

Known loose ends: the board-pose check has not been run on the heldout seeds; with pawns on neighbouring
squares (7 mm apart) the baseline scored 9/10 and the miss was not looked into, which a full chess position
needs; the accuracy target for now is hobbyist level, not the 3 mm of the calibration wizard.

## How a control step flows

```text
Policy.act(observation)            policy/        returns 1 to 16 actions (joint deltas + gripper)
        |
        v
SafetyFilter(target)               control/       position, velocity and acceleration limits;
        |                                         optional keep-out: brake if the command, or the
        |                                         braking path from it, would come too close to the scene
        v
Env.step(action)                   sim/           MuJoCo, 20 Hz; returns the next observation
        |
        v
runner: success, placement error,  eval/          per episode, then Wilson 95% intervals per task
        clipped steps, failure label
```

Every policy sees the same `Observation` and goes through the same filter, so their numbers are comparable.
Only policies that declare `privileged = True` are given ground-truth poses.

## Setup

Python 3.12 and [`uv`](https://docs.astral.sh/uv/).

```bash
uv venv --python 3.12 .venv
uv pip install --python .venv/bin/python -r requirements.txt
```

Run everything through `.venv/bin/python`. The package is not installed into the venv, so modules are run with
`PYTHONPATH=src` (pytest sets that itself). Anything that renders needs `MUJOCO_GL=egl` on a headless machine.

## Commands

```bash
# Fast tests: no GPU, no rendering
.venv/bin/python -m pytest -q

# M0: the robot model loads, holds still under gravity compensation, renders one camera frame
MUJOCO_GL=egl PYTHONPATH=src .venv/bin/python -m vaucanson.sim.check_model

# M1: scripted baseline on the dev seeds; --check applies the pass criteria and runs twice for determinism
PYTHONPATH=src .venv/bin/python -m vaucanson.eval.run --policy scripted --bank dev --check

# M1: how success falls as pose noise grows (mm, sigma per axis); this sets the perception target
PYTHONPATH=src .venv/bin/python -m vaucanson.eval.run --bank dev --sweep 0,2,3,4,5,10

# S1: the desk scene loads, the arm is clear of it, the baseline still works in it; writes runs/s1/*.png
MUJOCO_GL=egl PYTHONPATH=src .venv/bin/python -m vaucanson.sim.check_scene desk_v0

# The scan pictures in this README: the overview at 1920x1080 from the front (then saved as JPEG)
MUJOCO_GL=egl PYTHONPATH=src .venv/bin/python -m vaucanson.sim.check_scene desk_scan --no-baseline \
    --size 1920x1080 --view=85,-28,1.35 --look-at 0.32,0.25

# S3: random commands never breach the keep-out; baseline with it off and on
PYTHONPATH=src .venv/bin/python -m vaucanson.control.check_keepout

# C1: can the calibration recover a hidden base pose, tip offset and joint offsets from noisy touch points?
PYTHONPATH=src .venv/bin/python -m vaucanson.calib.touch --synthetic

# A1: the baseline on an imperfect arm, and how success falls as hidden joint offsets grow (degrees)
PYTHONPATH=src .venv/bin/python -m vaucanson.eval.run --bank dev --actuators guess_v0 --offset-sweep 0,0.5,1,2

# Test vectors: record what a policy does on one episode, then check a loaded policy still does the same
PYTHONPATH=src .venv/bin/python -m vaucanson.eval.testvectors record --policy scripted --out runs/vectors/scripted.npz
PYTHONPATH=src .venv/bin/python -m vaucanson.eval.testvectors verify --policy scripted runs/vectors/scripted.npz

# The printable pawn, from the same profile the sim uses
PYTHONPATH=src .venv/bin/python -m vaucanson.sim.pieces --stl assets/tasks/pawn.stl

# S2: turn a phone scan (in metres) into a scene and check it against the tape values.
# The scene goes to runs/scenes/desk_scan (git-ignored). Add --exclude-radius 0.25 if the arm is in the scan,
# and --clear-desk to remove everything standing on the desk top
PYTHONPATH=src .venv/bin/python -m vaucanson.scene.scan2sim <mesh> --name desk_scan --check

# Arm overlay: how small a joint or camera error shows up as lost overlap; writes runs/overlay/*.png
MUJOCO_GL=egl PYTHONPATH=src .venv/bin/python -m vaucanson.perception.check_overlay

# P1: external cameras find their pose from the board's corners; writes annotated pictures to runs/board_pose/
MUJOCO_GL=egl PYTHONPATH=src .venv/bin/python -m vaucanson.perception.check_board_pose

# Compare two eval result files on matched seeds, with an interval; refuses runs whose configs differ
PYTHONPATH=src .venv/bin/python -m vaucanson.eval.compare <a.json> <b.json>
```

Each check prints `PASS` or `FAIL` per part and exits non-zero on failure. Results go to `runs/`, which is not
tracked by git.

## Layout

```text
assets/
  library/              objects converted from asset libraries: projectsim (CC BY 4.0), Poly Haven (CC0), NASA
  parol6/               PAROL6 + MSG gripper MuJoCo model, vendored unmodified (CC BY 4.0)
  scenes/desk_v0/       the desk as boxes and cylinders, in the room frame
  tasks/pawn.stl        the pawn to print (mm), generated by sim/pieces.py; the same shape the sim uses
configs/
  actuator_profiles.json  the arm's own errors for sim/actuators.py; `guess_v0` is placeholders
  parol6_limits.json    joint limits, and the keep-out settings (off by default)
  firmware_joint_map.json  MJCF to PAROL commander joint mapping and firmware limits (data only)
  room.json             desk measurements, arm base pose, and where each number came from
  seed_banks.json       dev seeds (free to tune on) and heldout seeds (reported numbers only)
  tasks.json            task definitions
src/vaucanson/
  sim/
    model.py            the one place the robot model is built; adds our fixes on top of the vendored file
    env.py              what every env and policy agree on: Action, Observation, Env
    chess.py            the pawn-on-a-board environment; takes an optional scene
    pieces.py           piece shapes from one profile: collision stack, visual mesh, printable STL
    scene.py            loads a scene and adds it to the model as static env_* geoms
    actuators.py        an imperfect arm around any env: joint offsets, backlash, rounded readings, delay
    check_model.py      M0 check
    check_scene.py      S1 check
  control/
    kinematics.py       forward kinematics and damped-least-squares IK
    motion.py           move timing inside the velocity and acceleration limits
    safety.py           the limiter between policy and env; optional keep-out
    keepout.py          is a commanded pose clear of the scene?
    check_keepout.py    S3 check
  policy/
    base.py             the Policy interface
    estimator.py        what a policy believes about the board and pawns: ground truth, or no perception at all
                        (board from calibration, pawn assumed on the named square)
    scripted.py         the baseline: look, plan, grasp, check the grasp, place
  eval/
    runner.py           runs episodes through the safety filter and summarises them
    run.py              command line for the runner
    testvectors.py      record a policy's inputs and outputs; verify a loaded policy reproduces them
    live.py             one episode against a live arm: verify vectors, keep time, stop on trouble, log
    stats.py, compare.py  paired difference between two runs with a bootstrap interval; config fingerprint gate
  perception/
    geometry.py         pinhole camera maths and the conversions to and from OpenCV's camera frame
    board.py            the board's grid corners in an image, and the camera pose from them
    view.py             any episode rendered from a camera that is not on the arm
    overlay.py          the sim arm drawn over a camera image, with an overlap score
    check_overlay.py, check_board_pose.py  the two rendered checks
  calib/
    touch.py            C1: base pose, tip offset and joint offsets from touch points
  scene/
    scan2sim.py         S2: phone scan to scene
    library.py          fetches library objects and converts them to meshes and collision hulls
    textures.py         procedural textures (the wood floor)
hardware/               bring-up scripts for the real arm. A first draft, never executed. See hardware/README.md
tests/                  fast tests for all of the above (never for hardware/)
docs/images/            the pictures in this README
.github/workflows/      CI: the fast tests on pull requests and pushes to main
CLAUDE.md               conventions, sources and hard rules for working in this repo (AGENTS.md points to it)
PLAN.md                 milestones, pass criteria and results
```

## Conventions

- SI units and radians everywhere, in code, configs and logs.
- World frame: z up, origin at the arm base. Scenes are stored in a room frame (origin at the desk's front-left
  top corner) and moved into the world frame using the base pose in `configs/room.json`.
- Control runs at 20 Hz. An action is a joint delta for the six arm joints plus an absolute gripper target
  (0 = open, 1 = closed).
- The board is 8x8 with 21 mm squares (168 mm across), files a..h and ranks 1..8, a1 dark and nearest the arm
  on its left. The pawn has a 14 mm base and is 40 mm tall.
- Compare configurations on the same seeds, with at least 10 episodes per task. The `heldout` seeds are never
  used for tuning.

`CLAUDE.md` has the full list.

## What the simulation does not tell you

- Actuator gains, link masses and inertias in the upstream model are estimates, not measurements of a PAROL6.
- Velocity limits are taken from the PAROL commander and not confirmed on this arm; the acceleration limit is
  a placeholder.
- The simulated camera is not calibrated against the real one.
- The board-corner detector has only seen rendered pictures, with an ideal lens. It assumes a1 is a dark square
  and an unmirrored image, and gives no answer from very low angles or when a whole edge line of the grid is
  hidden. PLAN.md lists what a redteam run found.
- The desk scene is from a product listing and a description, not a tape measure (see Status).

## Hardware

Hardware trials are run by Eddie only. Code that talks to the real arm lives under `hardware/` and is never
imported or run by the simulation, eval or test code. What is there now is a first draft of the bring-up
scripts (joint check, touch-point logger, trial logger, gripper control, a chess trial runner), written from the PAROL6 API's source without the arm
and never executed. `hardware/README.md` has the bring-up order and the checklist.

## Use at your own risk

This software can move a real robot arm. An arm can pinch, hit, break what is around it and damage itself.
Nothing here has been run on hardware, and the simulation is not a guarantee of what a real arm will do (see
"What the simulation does not tell you").

You use this repository entirely at your own risk. The author accepts no responsibility and no liability for
any damage, injury or loss that comes from using it, whether to a robot, other property or people. It is
provided as is, with no warranty of any kind; the `LICENSE` file says the same in legal terms. If you run it on
a real arm, you are responsible for doing so safely: keep clear of the arm, keep an emergency stop within
reach, and check every limit and mapping against your own hardware first.

## Sources

- Robot model: Source Robotics `robot_descriptions` v2.19.1, `mujoco/parol6/`, CC BY 4.0. See
  `assets/parol6/ATTRIBUTION.md` and `assets/parol6/VENDORED.md`.
- Desk objects (lamp, laptop, mug, headphones, stapler, pencil case): projectsim SimReady Assets by projectsim
  by Kaedim, CC BY 4.0, converted to STL. See `assets/library/projectsim/ATTRIBUTION.md`. They are stand-ins,
  not scans of the real objects.
- Plant: Potted Plant 02 by Rico Cilliers, Poly Haven, CC0. See `assets/library/polyhaven/ATTRIBUTION.md`.
- Rocket: Saturn V model courtesy of NASA (NASA 3D Resources); use does not imply NASA endorsement. Geometry
  only, no textures. See `assets/library/nasa/ATTRIBUTION.md`.
- PAROL6 Python API (`PCrnjak/PAROL6-python-API`, GPL-3.0): called from `hardware/arm.py`, not included here
  and not installed by `requirements.txt`.
- Kinematics, safety filter and the structure of the scripted policy are ported from Eddie's own earlier work.

`CLAUDE.md` lists every source and what may and may not be copied from it.

## Licence

The code in this repository is under the MIT licence (see `LICENSE`).

Third-party assets keep their own terms. Two folders stay under CC BY 4.0:

- `assets/parol6/`: the PAROL6 MuJoCo model and meshes, vendored from Source Robotics' `robot_descriptions`.
  See `assets/parol6/LICENSE` and `assets/parol6/ATTRIBUTION.md`.
- `assets/library/projectsim/`: desk objects adapted from projectsim SimReady Assets (projectsim by Kaedim).
  See `assets/library/projectsim/LICENSE` and `assets/library/projectsim/ATTRIBUTION.md`.

Two more hold public-domain material: `assets/library/polyhaven/` (CC0) and `assets/library/nasa/` (not
copyrighted; credit NASA). Each has an `ATTRIBUTION.md`.
