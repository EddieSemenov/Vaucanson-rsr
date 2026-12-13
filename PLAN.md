# Plan

Thresholds for M1 onward are proposals to be tuned as each milestone runs.

Each milestone ends in one command that passes or fails from a clean checkout with the venv set up.

## Direction (set 2026-12-08)

The goal is an all-in-one real-to-sim-to-real platform for low-cost arms. Two parts are built here and are the
point of the project; the rest is integrated through thin wrappers.

- Built here: the per-arm calibration wizard, the paired sim/real evaluation with a gap report, and a robot
  profile format (model, limits, firmware joint map, gripper, camera) so a second arm can plug in.
- Integrated: phone scanning for the scene backdrop (small objects use known geometry; phone LiDAR is only good
  to about 1 cm on objects over 10 cm), the RAX fork as one way to get a controller, LeRobot for learned
  policies, cloud GPU only when a user without a GPU needs it.
- One flow: calibrate, scan, solve, evaluate, report. Each stage works alone. A broken integration must never
  block calibrate or evaluate. Pin the versions of wrapped tools.

Build order, replacing the M-number order below where they differ:

1. Real chess baseline (M4 brought forward). Pass: 50 logged real trials on randomised squares, at least 80%
   success, each failure labelled (perception, grasp, placement, collision), video kept.
2. Calibration wizard. Pass: tool-tip position error at 10 board points halves and is 3 mm or less at the
   median; real chess success does not fall; someone else completes it from the docs in 30 minutes.
3. Paired sim/real evaluation. At least four controller variants (scripted, scripted with deliberately wrong
   offsets, degraded perception, one RAX-compiled), about 30 real and 200 sim trials each. Pass: sim ranks them
   in the real order, correlation reported with confidence intervals, calibrated against uncalibrated sim
   compared. One success rate from one controller is not evidence: 18/20 has a 95% interval of 70% to 97%.
4. SO-101 port through the profile format. Pass: the same wizard and evaluation run on an SO-101.
5. Then: scan backdrop on the real desk (S2), one capped RAX agent session in sim (R1), cloud.

Deferred: M2 and M3 perception polish beyond what step 1 needs, M5, S4, S5. An optional fixed overhead camera
is allowed if the gripper camera alone holds step 1 back.

Stop or change course if: real success stays under 50% after six weeks for mechanical reasons (move to the
SO-101 first); sim ranking is no better than chance after calibration (ship the wizard alone); an official
per-arm calibration tool for the SO-101 appears (contribute to it).

## Changes proposed 2026-12-09 (bring-up prep; Eddie accepts or strikes each in review)

Context: the electronics are being built, so nothing can run on the arm yet. These are the things worth having
ready for the day it moves, and four changes to the plan above.

1. The base pose comes from the arm, not from a tape. His first scene passed its checks with the arm base 40
   degrees out (90 by eye, 50 measured), and only the arm's own recorded motion showed it. `configs/room.json`
   has `base_pose` as a guess. Track C below fits it from touch points instead. Tape stays for the furniture.
2. Randomise the arm, not only the scene. The variation streams cover start poses, lighting and camera
   jitter. Step 3's pass criterion (sim ranks controllers in the real order) depends at least as much on the
   arm's own errors: homing offsets, backlash, rounded readings, delay. Track A below adds them, on guessed
   numbers until bring-up measures them.
3. A fixed overhead camera becomes the default for step 1, not the fallback. M2 has not started, the gripper
   camera moves and is blocked at the grasp, and the target is 3 mm. A fixed view, with depth if possible and
   a plane fit to the desk, gives board and pawn positions directly; the gripper camera then does the final
   alignment. This replaces "optional ... if the gripper camera alone holds step 1 back" above. Not built yet.
4. Policies ship with test vectors, and the hardware runner refuses to start if they do not reproduce.
   Built: `eval/testvectors.py`. The runner itself is not written yet.
5. The scene's looks are frozen. The rocket, plant, wood floor and the splat plan move no pass criterion.
   Nothing more on S1, S4 or the splats until the real chess baseline (step 1) exists.

Also recorded, not started: R3 under the RAX track (skills cached from the agent's own successes).

Open question for bring-up: are the joint angles the controller reports step counts or encoder readings? The
API source reads like step counts. If so, logs show where the motors were told to be, a skipped step or sag is
invisible in them, and touch points or a camera are the only ground truth. It decides how much the trial logs
can be trusted for calibration.

## Session 2026-12-13: decisions and where things stand

Written so that a new session, in any tool, can pick up without the conversation these came from. The arm's
electronics are still being built, so nothing here has run on hardware.

Decided by Eddie
- Change 5 above (scene looks frozen) is lifted. Looks and a presentable demo are built alongside the
  measurements, not after them. Changes 1 to 4 were not explicitly accepted or struck.
- Cameras: two fixed external cameras plus the gripper camera is the supported setup. The count stays a
  setting; whether the second external camera earns its place is to be measured in sim.
- Camera pose comes from the board's own grid corners, solved with OpenCV. No printed markers and no
  orientation mark: the board is the same turned 180 degrees, and the convention "a1 is the corner nearest
  the arm on its left" settles it, since the board only moves a few millimetres and degrees between runs.
  Table corners are a secondary check that ties the board to the scanned desk, not a pose source.
- Accuracy target for now is hobbyist level, not the 3 mm of step 2. Do not over-build for precision yet.
- The desk is scanned with its clutter on, and the clutter is removed in sim to leave a clean worktop. Not
  built yet: `scene/scan2sim.py` needs an option that drops clutter from both collision and visual geometry.
- Scene reconstruction is compared across methods, scored the same way: (1) tape-measured boxes, `desk_v0`,
  the baseline; (2) LiDAR textured mesh; (3) Gaussian splat; (4) optionally photogrammetry from phone video.
  Three scores each: geometry against LiDAR depth, appearance against held-out real photos from the same
  viewpoint, and whether the policy's success rate changes with that backdrop.
- Other Reality Check teams' repositories may be read for ideas (CLAUDE.md, sources table). Copying still
  depends on the licence.
- The eval harness stays our own. It is not tied to one simulator or robot (see below), but an Isaac Lab
  backend is not being built now; the SO-101 port (step 4) is how generality gets shown first.
- The board stays 6x6 with 28 mm squares. An 8x8 board of that square size puts the far corners about 0.34 m
  from the base against about 0.31 m of straight-down reach; it needs tilted grasps and is a later option.
  Replaced later the same day: see "Board is 8x8 with 21 mm squares" below.

Built this session (all in sim; commands in CLAUDE.md)
- `perception/geometry.py`: pinhole camera maths ported from `cre-a-team-policy`, any image size, with
  conversions to and from OpenCV's camera frame. Camera pose from the board's 25 inner corners at 0.5 m:
  exact with exact pixels; 1.3 mm median, 2.2 mm worst, with 0.25 px noise.
  That MuJoCo renders agree with "integer pixel = pixel centre" was verified later the same day (below).
- `perception/overlay.py`, `perception/check_overlay.py`: the sim arm rendered from any camera pose and drawn
  as an outline over an image, with overlap (IoU) as the score. Sim against sim, one side view, 1280x720:
  a 1 degree error gives IoU 0.983 (base), 0.919 (shoulder), 0.957 (elbow); the camera 10 mm sideways gives
  0.820. Not done: a mask of the real arm from a real photo, which is the hard part.
- `eval/stats.py`, `eval/compare.py`: difference between two runs matched on task and seed, with a bootstrap
  interval and exact McNemar p; an unmatched version for sim against real; a fingerprint of the config files
  and simulator version in every result file, and a gate that refuses to compare runs whose fingerprints
  differ. Dev bank, 20 episodes: oracle against `scripted-blind` is +10% [0, +25], not separable; oracle
  against 5 mm pose noise is +40% [+20, +60].
- `opencv-python-headless` approved and pinned.

What the eval still lacks, biggest first
1. The real side: a report that reads the trial logs `eval/live.py` writes and sets them beside the sim runs.
2. Partial-progress scores (reached, grasped, lifted, placed), to show where a weak policy stops.
3. More tasks and episodes. 20 episodes cannot tell 90% from 100%.

Ideas taken from other work (nothing copied unless stated)
- DAVE team (termvato/DAVE, no licence): capture with an app that keeps LiDAR depth, per-frame phone poses
  and colour frames; align the scan by fitting floor and table planes, then to the sim's table; build the
  tabletop texture as the per-pixel median of many frames projected onto the table, which removes the arm
  and loose objects; score geometry as the percentage error between real depth and the same ray cast into
  the model; fit and check cameras against the rendered robot outline. Their warnings: one outline fit looked
  right and was 16 mm out, so check any fit against something independent; phone tracking drift smeared
  their fused scan by 3 to 5 cm; their Gaussian splat has no recorded result and cannot be relit.
- HFTeamA (termvato/HFTeamA, no licence): camera pose re-solved from the table on every run, so a knocked
  camera does not matter; arm base placed by touching known points (as track C does); aim corrected from
  logged grasps, 9 mm rms on 26 grasps. No real success rate was measured for any learned policy.
- Kaedim, yam-sim-harness-oss (Apache-2.0) and arXiv:2610.00731: carefully built assets cut the sim-to-real
  score error from 17.5 to 7.0 percentage points. Bootstrap intervals on the difference and a configuration
  gate, both now in `eval/stats.py`. Metric scale from a printed board of known size.

Waiting on Eddie
- A LiDAR scan of the desk from the iPad (mesh export with texture; a splat export too if the app offers
  one), and photos from three or four places a camera could be mounted, with rough positions noted.
- Tape measurements for `configs/room.json`. Given 2026-12-13 by description, not by tape: desk 1.0 x 0.5 m,
  about 0.75 m high; the back of the arm flush with the desk's left edge, the centre of the base about 33 cm
  from the back edge. `base_pose` is now x 0.1775, y 0.17, yaw 0 (was the placeholder 0.15, 0.25). Still
  wanted: tape values, and the yaw, which is assumed.
- With the base there, two things showed up in the desk checks. (1) The stand-in stapler's placeholder spot
  touched the board's far edge; it is moved to the back of the desk. S1 and the S3 eval pass again, 20/20.
  (2) S3 "contacts" fails: in the random-command test the gripper touches the desk top on 116 of 10000 steps,
  near the base (world x 0.08, y 0.13). Every command was clear of the keep-out, by 0.1 to 1.6 mm beyond the
  5 mm desk margin; the arm itself lagged its command by 0.2 to 0.28 rad and cut through. The keep-out checks
  the command, not where the arm is. It passed before only because the wall, 8 cm nearer then, kept the
  random commands out of that corner.
  Fixed 2026-12-13 (Eddie: go with the larger margin): the minimum distance to the desk top is now 20 mm for
  every link except the two fingers, which keep 5 mm (`min_distance_by_geom` takes per-link values). S3 passes:
  0 contacts in 10000 steps, 0 breaches, eval 20/20 with the keep-out off and on, 0 clipped steps. This is a
  margin, not a cure: the keep-out still checks the command, and the fingers at 5 mm are covered only because
  they did not happen to touch in this test. Slowing near the scene or checking measured joints are the next
  steps if contacts come back.

Next, in order
1. Board-corner detector on rendered images, then camera pose from it, scored against the true pose.
   Done 2026-12-13, see "Board corners and camera pose" below.
2. Camera placement scored in sim: how often the arm hides the board or pawn, and pixels per square.
3. The clear-desk option in `scene/scan2sim.py`, tested on the synthetic room. Done 2026-12-13, see S2.
4. The real-trial report (eval gap 1 above).
5. With the scan: run `scan2sim` on it, the median tabletop texture, the reconstruction comparison. The
   splat arm needs a GPU and new packages (ask first, hard rule 3), so it runs on the WSL machine.

Board corners and camera pose (step 1, done 2026-12-13, sim only)
- `perception/board.py`: `detect_corners` finds the grid's inner corners without needing all 25 (pawns and the
  arm hide some); `camera_pose` solves the camera pose in the board frame with OpenCV. `perception/view.py`
  renders any episode from a camera that is not on the arm.
- Check: `python -m vaucanson.perception.check_board_pose`. Dev bank, both tasks, arm in its ready pose, two
  external cameras per episode at random (0.40 to 0.65 m from the board, 30 to 65 degrees above the table, one
  each side), 40 pictures at 1280x720, camera numbers assumed equal to the gripper camera's.
- Pass criterion, approved by Eddie 2026-12-13 before any tuning: pose returned in at least 95% of pictures;
  no wrong pose (more than 5 mm out on the board); error on the board median 0.5 mm, worst 1.5 mm; camera
  position median 3 mm, worst 10 mm; rotation worst 1.0 degree. "Error on the board" is how far a pixel on a
  square centre lands from it when carried to the board through the estimated pose.
- Result on dev: 40/40 poses, none wrong; error on the board median 0.19 mm, worst 0.68 mm; camera position
  median 1.0 mm, worst 3.6 mm; rotation worst 0.34 degrees. These are numbers on the bank it was tuned on.
  The heldout bank has not been run.
- What made the difference: the arm's hard shadow crosses the board and pulls about one corner in eight off by
  1 to 5 px. Corners that disagree with one homography through the rest are dropped (median 19 of 25 kept).
- Pixel convention settled (it was "not verified" above): a verifier agent compared segmentation centroids of
  the squares with their projections, camera straight down: offset (-0.0003, +0.0001) px. MuJoCo renders agree
  with "integer pixel = pixel centre". The same agent recomputed all 40 rows of the report with its own code;
  they match.
- A redteam agent found silent wrong answers outside the check's ranges; three are now refusals (None) with
  tests: the sim floor's tiles taken for the board in small distant pictures; the half-turn picked wrongly for
  a camera nearly overhead; the quarter turn read from colours that cannot be told apart.
- Known limits, not fixed: assumes a1 is dark and the image is not mirrored (both give a confident wrong pose
  otherwise); no answer below about 25 degrees elevation, from behind the arm in most views, or at 640x360
  beyond about 0.8 m; about a third of `desk_v0` views give no answer (not looked into); the check uses the
  same ideal intrinsics to render and to solve, so lens distortion and a wrong field of view are untested; the
  half-turn is not really tested by the check, since the rough position it is given is always good enough.

Board is 8x8 with 21 mm squares (Eddie, 2026-12-13, sim only)
- A chess board is 8x8. Keeping the footprint (168 mm) and shrinking the squares from 28 to 21 mm keeps every
  square inside straight-down reach, which 8x8 at 28 mm does not. Files a..h, ranks 1..8, a1 dark.
- The pawn is unchanged (14 mm base, 40 mm tall), so pawns on neighbouring squares stand 7 mm apart, and the
  placement tolerance, a quarter of a square, tightens from 7 mm to 5.25 mm.
- Dev bank, 20 episodes, 6x6 at 28 mm then 8x8 at 21 mm:
  - M1 scripted baseline: 20/20, then 20/20 (median error 0.4 mm).
  - Pose-noise sweep at 0, 2, 3, 4, 5, 10 mm: 100, 100, 95, 75, 60, 20%, then 100, 95, 80, 60, 60, 5%. The
    perception target moves from about 3 mm to about 2 mm.
  - `scripted-blind` (no perception): 18/20, then 14/20.
  - A1 hidden joint offsets at 0.5, 1, 2 degrees: 20, 20, 10 of 20, then 20, 18, 8 of 20.
  - S1 desk scene 20/20, S3 keep-out pass, test vectors reproduce (re-recorded; old vector files are void).
  - Board-pose check: 40/40, error on the board 0.10 mm median and 0.41 mm worst, camera position 0.50 mm
    median (it was 0.19, 0.68 and 1.0 on the 6x6 board). 49 corners instead of 25; median 38 used.
- Fingers between neighbours: with distractor pawns allowed on adjacent squares (not a configured task; the
  clutter task keeps them two squares away) the baseline scored 9/10; one episode timed out with the pawn
  1.8 mm from its target. Not looked into. A full chess position needs this to work.
- Numbers elsewhere in this file from before this date are for the 6x6 board.
- For the real board: print or buy one with 21 mm squares. Nothing has been printed to the old size.

Where this runs
- Locally (WSL): the two setup commands in CLAUDE.md. Rendering already works there.
- Claude Code cloud sessions: the personal environment `vaucanson-rsr` installs the Mesa EGL packages and the
  venv at session start and sets `MUJOCO_GL=egl`. Its network does not allow Hugging Face or Poly Haven, so
  `scene/library.py` cannot fetch new objects there.

## Starting point

- An official PAROL6 MuJoCo model exists (`Source-Robotics/robot_descriptions` v2.19.1, CC BY 4.0) with the MSG
  gripper and a gripper camera. M0 vendors and verifies it; no URDF conversion.
- No hackathon repo contains a simulator we can copy. The MuJoCo engine in the winners' repos is the
  organisers', with no licence. The env here is written fresh, following its structure.
- All three top teams and Eddie's own entry won with the same shape: perception, then a scripted planner with
  damped-least-squares IK, then chunked joint deltas through a safety clamp. Every learned policy tried during
  the event (SmolVLA, pi0.5, FLUX 3 Action) scored 0 or was dropped. That shape is the baseline; VLAs are a
  later comparison against it.

## Task family

Start with chess-piece pick and place on a small printed board: move a named piece from one square to another,
success when it stands upright within tolerance of the target square centre. It is printable, has many
variants (piece, squares, clutter), and gives a placement error in millimetres. Board and piece sizes are set
from the arm's reach and the gripper's 105 mm maximum opening during M1.

A lightsaber-style task (holding and swinging a printed hilt, tracking a target) is dynamic rather than
pick-and-place and comes after M3 as a second family.

## M0: PAROL6 MJCF loads and is stable (done 2026-12-02)

Result: `MUJOCO_GL=egl PYTHONPATH=src .venv/bin/python -m vaucanson.sim.check_model` passes on MuJoCo 4.1.0.

- The shipped model has a permanent 9.3 mm collision between the base mesh and the shoulder mesh: its contact
  exclusion names `world`, but the mesh belongs to the fixed body `base_link`. The loader adds the missing
  exclusion at compile time; the vendored files are unchanged. Worth reporting upstream.
- Zero torque: stable, energy never rises. The arm sags slowly (shoulder up to 0.51 rad, elbow 0.29 rad in
  5 s) because of the model's heavy joint damping.
- Gravity compensation: zero drift over 5 s at 20 poses, with and without damping and friction. The same
  frictionless arm without compensation falls 1.6 rad, so the test is sensitive.
- Move and hold on the default position actuators: final error up to 0.011 rad at the shoulder and 0.005 rad
  at the elbow, a few millimetres at the gripper. M1 needs gravity feedforward or retuned gains, in our layer.
- Rendering works through EGL but in software (Mesa llvmpipe), about 45 ms per frame.
- Simulated `msg_camera` frames show the red TCP marker and a floor reflection of the arm; both must be turned
  off before perception work.

Work
- Vendor `mujoco/parol6/` (MSG, solid jaws) unmodified into `assets/parol6/` with licence and attribution.
- Model check script.

Runnable check: `.venv/bin/python -m vaucanson.sim.check_model`
- Loads with no compiler warnings; 6 arm joints, 2 coupled finger joints, 7 actuators; joint ranges match the
  values in CLAUDE.md.
- Zero-torque test: actuation disabled, 5 s from the `home` and `parked` keyframes and 10 random in-limit
  poses. No NaN, no entries in `mjData.warning`, energy never increases. The upstream model has heavy joint
  damping (25 Nms/rad) and 1.5 Nm friction loss, so the arm is expected to sag slowly or hold, not fall freely;
  the test records how far each joint moves.
- Gravity-comp test: actuation disabled, `qfrc_bias` applied as joint torque, 5 s from 20 random in-limit
  poses. Joint drift below 1e-3 rad. Repeated with damping and friction loss zeroed in a copy of the model, so
  the result tests the compensation and not the friction.
- Position-hold test: default position actuators hold 20 random poses for 5 s; reports steady-state error,
  which shows how much the estimated gains sag under gravity.
- Renders one `msg_camera` frame with `MUJOCO_GL=egl` to `runs/m0/` and reports whether EGL was hardware or
  software.

## M1: eval harness runs on the PAROL6 MJCF with a scripted baseline (done 2026-12-02)

Result: `PYTHONPATH=src .venv/bin/python -m vaucanson.eval.run --policy scripted --bank dev --check` passes.

- Scene: 6x6 board of 28 mm squares centred 0.21 m in front of the base (sized from a reach map: pointing
  straight down, the gripper covers a disc of about 0.31 m radius), cylinder pawn 14 mm x 40 mm, 8 g
  (replaced by a pawn shape on 2026-12-10; see "Pawn shape" below for the numbers on it).
- Scripted baseline with ground-truth poses, dev bank: 20/20 episodes (95% interval 84 to 100%), median
  placement error 0.5 mm, median time 11 s, no safety-clipped steps, second run identical hash for hash.
- Pose-noise sweep (sigma per axis on pawn and board positions, redrawn at every look), 20 episodes each:
  0 mm 100%, 2 mm 100%, 3 mm 95%, 4 mm 85%, 5 mm 70%, 10 mm 25%. So perception needs to be good to
  about 3 mm; that is the M2 target.
- The shipped gripper servo squeezes a pawn with about 0.6 N and drops it in transit. The real MSG is rated 31
  to 76 N with force control, so the sim gripper is now a stiff servo capped at 5 N.
- Deviations from the plan below: forward kinematics and the Jacobian come from MuJoCo on a private copy of
  the robot model instead of an exported JSON chain (the IK algorithm is the one from `kin.py`); distractor
  pawns are kept at least two squares from the start and target squares, because the 24 mm thick jaws cannot
  reach between adjacent pawns; no skill yet for a pawn that has fallen over (reported as a plan failure).
- Not modelled: collisions between the arm and the scene during transit are not checked by the planner.

Work
- `Env` protocol: `reset(task, seed)`, `step(action)`, `state_hash()`. In-process, no HTTP.
- `Policy` interface: `load()`, `act(obs) -> chunk of up to 16 actions`. Observation: one camera image, joint
  positions and velocities, end-effector pose, gripper, instruction. Every policy, scripted or learned, sits
  behind this.
- Chess env: table, board, pieces; task as data; seeded variation with independent random streams (start
  poses, lighting, camera jitter); success test with a hold period.
- Kinematics and IK ported from `cre-a-team-policy/policy/kin.py` (chain exported from the PAROL6 MJCF),
  motion timing under per-step joint limits.
- Safety filter ported from `aiengine-nov26/safety.py` with PAROL6 limits from config.
- Scripted baseline using ground-truth piece poses: look, plan, grasp, check the grasp, place, re-plan on
  failure.
- Episode runner with named seed banks (`dev`, `heldout`), Wilson 95% intervals, a failure label per episode
  (IK, grasp, placement, timeout, limit), and a perception-noise option that perturbs the ground-truth poses.

Runnable check: `.venv/bin/python -m vaucanson.eval.run --policy scripted --bank dev`
- Completes every task and seed, writes `runs/m1/eval_results.json`.
- A second run gives identical state hashes and results.
- Scripted baseline succeeds on at least 90% of episodes; safety-clipped steps below 5%.
- The noise sweep reports success rate at 0, 2, 5 and 10 mm of pose noise. This sets the M2 target.

### Pawn shape (2026-12-10)

The cylinders are replaced by a pawn-shaped piece, `sim/pieces.py`. One profile gives the sim's collision
shape (a stack of 1 to 2 mm cylinders and a sphere for the head), the mesh shown in renders, and the printable
part `assets/tasks/pawn.stl`, so the piece on the real board is the piece in the sim. Same footprint and height
as the cylinder (14 mm base, 40 mm tall). The collar and the head are both 11 mm across, so parallel jaws meet
it at two heights and it cannot swing in the grip. Printed solid in PLA it weighs 3.6 g (the cylinder was set
to 8 g). `ChessEnv(piece="cylinder")` still gives the old shape.

Every number above this note, and in tracks A and M4, was measured on cylinders. Measured again on the pawn,
scripted baseline, dev bank, no change to the policy:

- M1 check: passes, 20/20, median placement error 0.3 mm (cylinder 0.4), median time 11.4 s.
- Pose-noise sweep: 0 mm 100%, 2 mm 100%, 3 mm 95%, 4 mm 75% (cylinder 85%), 5 mm 60% (70%), 10 mm 20% (25%).
  The pawn is less forgiving above 3 mm; the M2 target of about 3 mm stands.
- Hidden joint offsets: 20/20 up to 1 degree (1.9 mm at 1 degree), 10/20 at 2 degrees (cylinder 12/20).
- `--actuators guess_v0`: 20/20, median 0.8 mm, worst 3.7 mm.
- `--policy scripted-blind`: 18/20, median 4.0 mm, both failures placement. Same as the cylinder.
- S3 keep-out check: passes.

Not checked: how it looks. This machine had no OpenGL, so nothing was rendered; the mesh is closed and wound
outward (checked with trimesh), but run the S1 check and look at `runs/s1/*.png`. Not printed either: the
underside of the head is an overhang of about 50 degrees, which should print without support but is untested.

Only the pawn exists. Other pieces need a profile each in `sim/pieces.py`; a knight is not a solid of
revolution and would need its own mesh.

## M2: perception on the gripper camera, reported as pose error

Work
- Data generator: renders `msg_camera` views with ground-truth poses and visibility from segmentation
  renders, at the look pose and at hover poses above pieces.
- Estimator, in two steps: a classical baseline (segmentation, then back-projecting pixels to the table plane
  using forward kinematics, as in `cre-a-team-policy/policy/perception.py`), then a small keypoint network if
  the baseline misses the target.
- Evaluation on held-out scenes with Hungarian matching.

Runnable check: `.venv/bin/python -m vaucanson.perception.eval`
- Reports per piece: detection rate, position error (mm), yaw error (degrees), class accuracy, false
  positives; median, 90th percentile and maximum. Writes `runs/m2/pose_error.json`.
- Pass: median position error below the noise level at which M1's baseline keeps 90% success.

## M3: closed-loop placement success rate on held-out tasks in sim

Work
- Scripted policy runs on the M2 estimate instead of ground truth. No privileged state reaches the policy.
- Wrist-camera refinement before grasp and a placement check after release.

Runnable check: `.venv/bin/python -m vaucanson.eval.run --policy scripted-vision --bank heldout`
- Success rate per task with a 95% Wilson interval, next to the privileged baseline on the same seeds, with
  failures split into perception, planning, grasp and placement.
- "Held-out" means seeds and task variants that were never used while tuning. Until `~/parol6-sealed` exists
  this is a seed bank in the repo that tuning runs are not allowed to touch. If Eddie later writes private
  tasks into `~/parol6-sealed`, Eddie runs this command on them and shares the numbers.

## M4: hardware trials, run by Eddie only

I do not open serial ports, command the arm, or run anything that does.

What I prepare
- `hardware/`: a driver and a trial logger that apply `configs/firmware_joint_map.json`. Written and reviewed,
  never executed by me.
- Limits check: sim limits against the commander's limits, with every mismatch listed. Done as data
  (2026-12-07): `configs/firmware_joint_map.json` lists them and `tests/test_firmware_map.py` recomputes them.
  The sim allows more range than the firmware on shoulder (0.02 rad low side), elbow (0.04 / 0.12), wrist_1
  (0.16 each side) and wrist_2 (0.53 each side). The scripted baseline stays inside the firmware range on the
  dev bank; its closest approach is wrist_2 at -1.367 against -1.571. Decided 2026-12-07: `configs/parol6_limits.json`
  is clamped to the firmware range (rounded inward to 1e-4 rad), and IK now uses the same limits. M1, S1 and S3
  give the same results as before (M1: 20/20, median error 0.4 mm, no clipped steps).
- Joint mapping (2026-12-07): firmware = mjcf + [0, -pi/2, pi, 0, 0, pi], all signs +1, fitted from the
  official API's URDF against the vendored MJCF. The commander standby pose is the MJCF zero pose with the base
  turned +pi/2. Check on the arm before trusting it: jog each joint from standby and compare against the sim.
- TCP: the API's MSG tool TCP and our `tcp_link` differ by a constant 11.9 mm. Measure the real jaw centre
  before using Cartesian moves.
- Offline replay: a recorded or planned command stream is run through the safety filter and the sim first.
- A camera check that compares a real gripper-camera photo with the sim render at the same joint pose.
- Pre-trial checklist: speed scaling, clear workspace, e-stop within reach.

Runnable check (Eddie): N trials per task on the arm; `.venv/bin/python -m vaucanson.eval.report <logs>`
prints sim versus real success rate and placement error.

Written 2026-12-09, never executed (see `hardware/README.md` for the bring-up order):
- `hardware/joint_map.py`, `hardware/arm.py`: the joint mapping applied at the API boundary, and a wrapper
  over the official API that connects to a controller Eddie has started, defaults to the API's simulator,
  caps speed at 20%, and refuses targets outside the limits or moves over 20 degrees.
- `hardware/jog_check.py`: the "jog each joint from standby and compare against the sim" check above.
- `hardware/touch_log.py`, `hardware/trial_log.py`: touch points for track C, and a 20 Hz log of every move.
- `hardware/real_env.py`, `hardware/run_policy.py` (added later the same day): the arm behind the `Env`
  protocol (streamed joint targets, MSG gripper through the API's tool interface), and one chess trial from
  the command line with Eddie's verdict and failure label logged per trial.
- Still to write: camera capture, and the report over the trial log.

Tested in sim the same day, because the logic is not in `hardware/`:
- `eval/live.py`: the loop `run_policy` runs. It refuses a privileged policy and one that does not reproduce
  its test vectors, keeps real time at 20 Hz, logs every step, and calls `stop()` on a tracking error, a
  non-finite action, a late step inside a chunk, an exception or Ctrl-C. A slow `act()` between chunks is
  a pause, not a stop. `tests/test_live.py` drives it with `ChessEnv` standing in for the arm.
- `KnownBoardEstimator` and `--policy scripted-blind`: no perception. The board is where the touch-point fit
  says (or nominal in sim), the pawn is assumed on the centre of the start square, one attempt. This is what
  can run on the arm before M2 exists, and the floor perception has to beat.
  Dev bank, perfect arm: 18/20 (95% interval 70 to 97%), median placement error 4.1 mm, both failures
  placement. In sim the board is up to 5 mm and 5 degrees from nominal and the pawn up to 3 mm off-centre, so
  that is the price of not looking. Step 1's pass mark is 80%, so blind could pass it on a carefully placed
  board, but the interval says 20 trials cannot tell 80% from 90%.
- `ScriptedPolicy` gained `speed_scale` (plan slower), `table_z` (the real desk height from the fit) and
  `max_attempts`. Defaults leave M1 unchanged.

## M5: VLA side-by-side in sim

Does not depend on M4.

Work
- Recorder: the scripted expert generates demonstrations in sim in LeRobot dataset format, with commands
  recorded after the safety filter.
- One wrapper per model behind the M1 `Policy` interface: SmolVLA first (fits the 16 GB GPU and the fine-tune
  pipeline is already written), then pi0 or pi0.5, OpenVLA, GR00T and FLUX 3 Action as compute allows.
- Same seeds, same episode budget, same camera for every model.

Runnable check: `.venv/bin/python -m vaucanson.eval.run --policy <each> --bank heldout`
- One table: success rate with interval, placement error, time to finish, inference latency, training cost,
  for each model and for the scripted-vision policy.

Open
- The larger models will not fine-tune on a 16 GB card. They need rented GPUs, which is a cost decision for
  Eddie per model.

## R: RAX side track (separate repository)

RAX (robot-agent-exploration/rax) lets a coding agent explore a robot through MCP tools, then compiles what
worked into a controller. It lives in a fork outside this repository (see CLAUDE.md). Plan, for the record:

- R1: a RAX simulation backend that wraps `ChessEnv` on `dev` seeds. The agent's compiled controller is
  reported next to the scripted baseline on the same seeds; Eddie runs `heldout` once.
- R2: a real-arm backend over the official `parol6` API, after M4 prep, operated by Eddie only.

Nothing in this repository changes for R1 or R2 beyond the data files RAX reads.

R1 status (2026-12-08): the backend is merged in EddieSemenov/rax (`real/franka`, robot `parol6_sim`, see its
`docs/PAROL6_SIM.md`). Driven through its tools with ground-truth poses standing in for perception, scripted pick
and place scored 10/10 on `pawn_move` and 10/10 on `pawn_move_clutter` (dev seeds, 0.2 to 0.6 mm placement error).
Next: one real agent session, logging exploration time against compiled-controller time.

- R3 (recorded 2026-12-09, not started; after R1 and the real chess baseline): a skill cache. The agent is
  slow and general; what it has solved once should be fast the second time. Three tiers, cheapest first:
  (a) the compiled controller from a successful session, saved as a named skill with parameters (RAX already
  does most of this; R1's "exploration time against compiled-controller time" is the first data point);
  (b) after about 50 successful runs of one skill, distil them into a learned policy (ACT through LeRobot),
  using M5's recorder pointed at the agent's runs, which also covers the PAROL6 having no leader arm for
  teleoperated demonstrations; (c) an RL fine-tune in sim only for skills used often where speed or precision
  matters. At run time: learned policy if confident, else the cached code, else the agent from scratch.
  The hard part is deciding that a new situation is one already seen; a wrong yes trades a slow success for
  a fast failure, so every cached skill needs a confidence it reports and a fallback. The agent, cache and
  router live in the RAX fork. This repository's part is unchanged: each cached skill or distilled policy
  is one more `Policy` evaluated on the same seeds. The plot to aim for: task time and success rate against
  number of repetitions, on the real arm.

## C: calibration track (touch points)

`calibrate` is the first stage of the flow and step 2 of the build order. This is its first piece.

### C1: base pose, tip offset and joint offsets from touch points (solver done 2026-12-09; no real log yet)

Result: `PYTHONPATH=src .venv/bin/python -m vaucanson.calib.touch --synthetic` passes.

- Input: a touch log, i.e. reported joint angles with the tool tip on points known in a reference frame (board
  squares are built in). `hardware/touch_log.py` records one; it does not move the arm.
- Fits the base pose in that frame (x, y, z, yaw; `--full` adds a tilt), the tip offset in the TCP frame, and
  a constant offset on any joints named with `--joint-offsets`. Levenberg-Marquardt with a numerical Jacobian,
  no new package. Reports a standard error per parameter and the residual per touch.
- Synthetic check, hidden base 50 degrees and 214 mm from the starting guess, 0.5 mm noise on each point:
  12 touches recover base and tip so that the tip at 50 fresh poses is predicted to 0.40 mm at the median and
  0.90 mm at worst; 24 touches with shoulder and elbow offsets of 0.8 and -0.6 degrees also hidden give
  0.42 mm and 0.56 mm. Fit residual falls from 347 mm to 0.8 mm rms.
- Single parameters are less sure than the tip: the base position and the tip offset partly trade against
  each other (about 1 mm standard error each from 12 touches). What the arm uses is their sum.
- Straight-down touches cannot separate the tip offset from the base position; the fit reports those
  parameters as not determined instead of returning a number. Touches need the wrist tilted on some points.
- This addresses the 11.9 mm gap between the API's MSG TCP and `tcp_link` noted under M4: the fitted tip
  offset is the measured answer.
- Not done: writing the result back into `configs/room.json` (by hand for now, from `runs/calib/touch_fit.json`);
  camera mount, backlash and friction, which the wizard also needs; a run on real data.

Runnable check on the arm (Eddie): touch at least 10 board points, fit on half, predict the other half. Pass,
from step 2 above: median tip error 3 mm or less and at most half of what the uncalibrated model gives.

## A: actuator track (the arm's own errors in sim)

### A1: imperfect-arm wrapper (done 2026-12-09, on guessed numbers)

`sim/actuators.py` wraps any `Env`: hidden joint offsets drawn per episode, backlash, rounded readings, and a
delay on readings and on commands. The policy sees what the real arm would report, including a TCP pose
computed from the wrong joint angles. Success is still judged on the true state. Profiles are in
`configs/actuator_profiles.json`; `guess_v0` is placeholders (0.5 degrees of offset, 0.3 to 0.5 degrees of
backlash, one microstep of rounding, one control step of delay each way), each marked as a guess.

Results, scripted baseline with ground-truth poses, dev bank, 20 episodes each:

- `--actuators none` (the default): the wrapper is skipped, so M1 is unchanged: 20/20, median error 0.4 mm.
- `--actuators guess_v0`: 20/20 (95% interval 84 to 100%), median placement error 0.8 mm, worst 3.9 mm.
- Hidden joint offsets alone (`--offset-sweep`), uniform within the value on every joint:
  0.25 degrees 20/20 (0.7 mm), 0.5 degrees 20/20 (1.0 mm), 1 degree 20/20 (1.8 mm),
  2 degrees 12/20 (95% interval 39 to 78%; 5 timeouts, 2 plan failures, 1 grasp failure).
  So without calibration the baseline survives joint-zero errors of 1 degree and not of 2. Homing
  repeatability, or the joint offsets fitted in C1, has to land inside that.
- These add to perception error, they do not replace it: the pose-noise sweep in M1 was run on a perfect arm.

Not modelled: gravity sag, friction, a skipped step. The backlash starts centred and gravity does not preload
it, which is the worst case for a reversing joint. Replace `guess_v0` with a `measured_v1` profile from the
bring-up measurements listed in `hardware/README.md`, then rerun both sweeps.

## S: scene track, my desk in sim

A side track to M2–M4, not a replacement. It turns a phone scan of my desk into geometry the existing env can load, so that (a) the planner and safety filter know about real obstacles and (b) camera frames in sim show my real desk instead of an empty table. It doesn't touch the robot model, IK, eval runner or policies.

Why it matters for the main line: M1 notes that arm-to-scene collisions in transit aren't checked and the safety filter is joint-space only, and M4's camera check needs a sim scene that looks like the real one.

Conventions: as in CLAUDE.md. The scene is stored in its own room frame, and `sim/scene.py` transforms it into the world frame (origin at the arm base) using the measured base pose. Scene geometry is added through `MjSpec` in our layer, the same way `sim/model.py` patches the vendored model. The vendored files stay unchanged.

Approvals needed before S2 (hard rule 3): `trimesh` (mesh loading and plane fitting) and `coacd` (convex decomposition). Nothing else.

### S1: desk scene from tape measurements (done 2026-12-06, on placeholder measurements)

Result: `MUJOCO_GL=egl PYTHONPATH=src .venv/bin/python -m vaucanson.sim.check_scene desk_v0` passes.

- Scripted baseline on the dev bank: 20/20 with the desk scene and 20/20 without, same median error and time.
- Nearest arm-to-scene distance: 61 mm at `home`, 45 mm at `parked` (both to the desk top).
- Nothing is tape-measured yet. Desk size is from the product listing; the arm base pose, the positions and
  widths of the lamp, plant and rocket, and the whiteboard thickness are placeholders, each marked in
  `configs/room.json`. Loose desk items and the second desk are not in the scene.
- Added 2026-12-07: the lamp cylinder is replaced by `articulated_desk_lamp` from the projectsim library
  (frozen at its default pose), and a laptop, mug, headphones, stapler and pencil case stand on the desk. The plant cylinder is replaced by a Poly Haven plant (CC0) and the rocket
  cylinder by NASA's Saturn V, both scaled to the heights in `room.json`. They
  are stand-ins with placeholder positions, flat colours and convex-hull collision; the check still passes
  with the same numbers. `scene/library.py` fetches and converts them; scenes place them with `type: asset`.
- Looks, 2026-12-07: cool grey wall (now 4 m wide, floor to 2.4 m), a procedural dark wood floor
  (`scene/textures.py`; scenes can name a floor texture), black desk legs and frame rails, and the desk's two built-in shelves on the right. The legs, rails and
  shelf sizes are assumed, not measured; they are collision geometry below the desk top. This is a stopgap
  until the room is modelled with Gaussian splatting.
  None of this is Eddie's real room.
- Deviations from the plan below: with a scene the floor plane drops to the real floor, so the desk top is the
  support surface; unused pawns wait on that floor under the arm base; the check renders at 640x360.

- `assets/scenes/desk_v0/`: desk top, wall behind, monitor, shelf and anything within 0.5 m of the base, as boxes and cylinders measured with a tape. `configs/room.json`: dimensions, the arm base pose on the desk, and the source of each value.
- `sim/scene.py`: `add_scene(spec, scene_dir, base_pose)` adds static geoms named `env_*`. `ChessEnv` takes an optional scene. Default behaviour, and every existing test, stays unchanged.
- Runnable check: `PYTHONPATH=src .venv/bin/python -m vaucanson.sim.check_scene desk_v0`
  - Loads with no warnings. No contact between the arm and `env_*` geoms at `home`, `parked` and over a 5 s settle.
  - The M1 scripted baseline with the scene still scores within its dev-bank interval (same seeds).
  - Renders one `msg_camera` frame and one overview frame to `runs/s1/`.

### S2: scan to scene (converter written 2026-12-06; first real scan 2026-12-13)

Status: `scene/scan2sim.py` and its test on a synthetic room pass, and the runnable check below passes on one
real scan of the desk.

- Real scan, 2026-12-13: Scaniverse Classic on the iPad, mesh mode, GLB export, 280,250 faces, y up, the arm
  standing on the desk. Run with `--exclude-radius 0.25` and the base pose of draft PR #20 (0.1775, 0.17).
  Desk top 0.992 x 0.478 m against 1.0 x 0.5; desk height 0.741 m against 0.75 (9 mm off, the limit is 10, and
  0.75 is a listing figure, not tape); wall 0.1 degrees off the desk edge, 16 mm behind it. 25 clutter hulls,
  27 collision geoms. S2 PASS and S1 PASS (clearance 45 mm, scripted 20/20 on dev with and without the scene).
  Without `--exclude-radius` the scanned arm became obstacles around the sim arm and both checks failed.
- Added the same day: the scan's colour (a GLB is written whole, one OBJ and one image per colour image
  in the file; other formats stay grey and decimated); `--exclude-radius` also cuts the scanned arm out of the visual
  mesh; scan scenes are written to `runs/scenes/<name>` (git-ignored) and load by name from there. Eddie,
  2026-12-13: the real scan is used, never committed. That covers the scene and pictures rendered from it.
  Changed later the same day (Eddie): pictures rendered from the scan may be shown in the repository, for the
  README and demos. The scans (8 and 16 MB) and the scenes made from them (about 60 MB each) still stay out.
- Second app, same day: Polycam, GLB export (three parts, three colour images; the converter now writes one
  visual mesh per image). Same options. Desk top 0.956 x 0.451 m, height 0.758 m (8 mm off), wall 0.6 degrees
  off and 25 mm behind, 19 hulls, 24 collision geoms. S2's tape comparison passes, but the S1 load check fails:
  the desk top is 44 and 49 mm smaller than room.json. Not investigated: it may be the rectangle fit on a top
  partly hidden by clutter, or the scan's scale. Scaniverse is 8 and 22 mm small on the same desk. Height is
  9 mm low in one app and 8 mm high in the other, so a tape measurement is needed to rank them on height. The
  Polycam picture is cleaner. Scaniverse is the scene in use (`desk_scan`); Polycam is `desk_scan_polycam`.
- Clear desk, 2026-12-13: `--clear-desk` drops everything standing on the desk top (over the fitted top, more
  than 12 mm above it, not part of a wall) from collision and from the visual mesh. A visual-only box in the
  scan's median desk colour sits 3 mm under the desk plane and shows through the gaps, including the one under
  the scanned arm; it is written for every scan scene. Tested on the synthetic room (both boxes on the desk go,
  a lamp on the cabinet beside it and the wall stay). On the Scaniverse scan: S2 and S1 PASS, 20/20, 25
  collision geoms (27 without the option); scene `desk_clear`. On the Polycam scan the same desk-size failure
  as before; scene `desk_clear_polycam`. Seen in the pictures: the cutting mat stays (it is flat, within the
  surface band); the gaps are a flat brown, plainer than the wood; a few scraps of scanned objects within
  12 mm of the surface and near the wall remain. The two real scenes were judged by eye, not scored.
- Still open on the real scan: gaps in the desk top are filled only with a flat colour; S3 has not been run
  against the scanned scene; the Polycam desk size is unexplained; one scan per app.

- Synthetic room (floor, desk, wall, a cabinet top at desk height 11 cm away, two boxes; 1 mm noise, turned,
  tilted 0.4 degrees, y-up or z-up): desk height within 1 mm, desk size within 2 mm, wall yaw within 0.1
  degrees, the box near the arm becomes hulls and the one 0.75 m away is dropped.
- The tape values in `room.json` are used to recognise the desk (height within 10 cm, size within 15 cm) and
  to place the arm base; the fitted values are then compared with them.
- "Desk edge yaw" is measured as the angle between the desk's back edge and the wall behind it; the tape value
  is 0 (desk against the wall) unless `room.json` gives `wall.yaw_to_desk`.
- Deviations from the plan below: the decimation is vertex clustering written here (no extra package);
  clutter is cut at 5 cm below the desk top, so desk legs and the floor are not collision geometry; any large
  vertical surface becomes a thin box, not only room walls; collision geoms are hidden in renders and the
  scan mesh is shown instead; the scene format gained mesh geoms.
- Not handled: an arm standing on the desk in the scan (use `--exclude-radius` or scan without it); a desk
  whose floor is not in the scan (the height check then fails); scan colour (S4).

- Input: a mesh exported from a phone LiDAR scan app (try Scaniverse and Polycam on the desk, and keep whichever measures the desk height closer to tape).
- `scene/scan2sim.py`: load the mesh, reject it if it isn't in metres, gravity-align with a RANSAC floor or desk plane, fit the desk top and walls as boxes, decompose clutter within 0.6 m of the base into CoACD hulls (capped count), drop the rest, and write the same format as `desk_v0`. Keep a decimated visual mesh with no contacts (`contype=0`).
- Runnable check: `PYTHONPATH=src .venv/bin/python -m vaucanson.scene.scan2sim <mesh> --check`
  - Desk height within 10 mm and desk edge yaw within 2° of the tape values in `room.json`.
  - Fewer than 150 collision geoms. Passes the S1 checks.
  - A unit test on a synthetic mesh with known planes (no scan file in the test suite).

### S3: keep-out in the safety layer (done 2026-12-06, on the placeholder desk scene)

Result: `PYTHONPATH=src .venv/bin/python -m vaucanson.control.check_keepout` passes.

- 10,000 random-target commands through the filter: none breaches the keep-out (it braked on 5,415 steps); the
  same targets without it breach on 3,183. Stepped in the simulator: no arm-to-scene contact in 10,000 steps.
- Scripted baseline in the desk scene, dev bank: 20/20 with the keep-out off and on, 0 clipped steps and 0
  keep-out stops either way. Nothing in `desk_v0` is in the baseline's way, so the planner's detour is only
  exercised by unit tests (a post between two squares).
- Settings: 20 mm minimum distance, 5 mm to the desk top, TCP kept over the desk and 10 to 600 mm above it.
  Starting values, not tuned. Off by default.
- How it works: a command is accepted only if it and the whole braking path from it are clear; otherwise the
  filter brakes from its previous state. Poses are checked once per control step, on convex hulls of the arm
  meshes. Loose pawns and the board are not part of the check.
- Deviations from the plan below: the check lives in `control/keepout.py` and is called from
  `control/safety.py`; the workspace box is derived from the scene's `desk_top` rather than given in world
  coordinates; the runner takes an optional filter so runs with and without can be compared.

- Extend `control/safety.py` with an optional Cartesian check: a workspace box above the desk, plus a minimum distance between the arm's collision geoms and `env_*` geoms (MuJoCo distance queries), checked on the commanded target before it's sent. Configured in `configs/parol6_limits.json`, off by default.
- The scripted planner rejects or replans transit paths that breach the margin.
- Runnable check: property test where random joint targets never produce an `env_*` contact with the check on; the eval run reports clipped steps with and without it.

### S4: camera realism for M2
- Apply a scan texture (or photos) to the desk scene. Optionally randomise background clutter from the scanned objects in the variation profile.
- Runnable check: the M2 estimator evaluated on the plain table and on the desk scene, same seeds. Report the gap.

### S5: real-to-sim camera check (feeds M4)
- Once a real gripper-camera photo exists at a known joint pose, overlay it on the sim render of the scanned scene. Report the reprojection error of a few desk corners in pixels.
- Eddie takes the photo. Nothing here touches the arm.

Later, not now: Gaussian splat visuals, and a Morpheus scene importer (small, since the format is fixed).
