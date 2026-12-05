# so101-calib

M2 of my [SO-101 series](https://github.com/hujunhan/so101-core). It calibrates the arm and its cameras and
splits the end-effector error into its sources: servo behaviour (latency, gravity sag, deadband, backlash),
camera intrinsics (the wrist camera with a ChArUco board, the ZED 2 checked against its factory calibration),
hand-eye calibration (wrist camera eye-in-hand, ZED 2 eye-to-hand) and an error budget over all of them.

Demo target: click a point in the ZED image and the gripper tip goes there; an error heat map over the
workspace, in mm.

Status (2026-11-09): done (S1-S6); the ZED was located again in the rebuilt workspace. Open points are in
"Handed to M3 and M5".

## Summary

1. Servo model: error = c * tau + side * (b + k |tau|) + o, with URDF gravity torques. Fitted on 16 poses
   without payload, it predicts a 100 g payload run: 0.84-0.91 -> 0.14-0.21 deg RMS on lift and elbow. The
   servos answer after 50-55 ms. P = 32 instead of LeRobot's 16 halves the sag.
2. Feed-forward from that model: M1's circle at 2 / 5 cm/s goes from 2.0 / 3.8 mm to 0.6 / 0.7 mm median
   (3-5x).
3. Cameras: wrist camera 0.23 px (0.24 px held out). The ZED's factory calibration predicts my data as well as
   my own fit, and its stereo measures 25 mm squares as 25.08 mm.
4. Elbow zero 7.3 deg off. LeRobot puts zero at the middle of the recorded range, and this elbow's range is not
   symmetric. Found with hand-eye calibration: one offset predicts a run it was not fitted on 4x better
   (19.4 -> 4.7 px). S2's touch data agree (8 -> 4.5 mm), and so does the arm by eye (the forearm is level at
   the model's zero). Now in so101-core's joint map, with safety limits that respect the readings.
5. Camera poses: the wrist camera on the gripper to ~1.5 mm, the ZED in the base frame through the shared iPad
   board. The table's height agrees with the URDF to ~1 mm.
6. Error budget: ~1-2 mm per term near the calibrated region; far poses add several mm that no joint or link
   model explains (S5). The ZED itself is consistent to 1.3 mm. Click-to-point works: the jaw tip goes 1 cm
   above a point clicked in the ZED image.
7. Touching points by hand (S2, stopped) did not calibrate this arm. The pointer slid and the hand bent the
   arm; the residual stayed at 3.5 mm, random per touch.

## What M1 hands over

From [so101-kinematics](https://github.com/hujunhan/so101-kinematics) (README, "Handed to M2"):

- The model and the arm disagree. A torque-off ruler check gave 8.66 cm by FK for 10 cm on the table, with the
  heights consistent to 1.6 mm. A calibration zero offset of a few degrees on the elbow or wrist would explain
  it; two points cannot say which.
- A joint model of the servos, fitted on four drawing runs: about 100 ms delay on every joint (part of it is
  the measurement), 0.9 deg of elbow sag, 0.1-0.4 deg of deadband. Not yet compensated; a feed-forward run
  (command ~100 ms ahead, add the sag) is the direct test.
- Open, and needed later for grasping (M5): cold-start IK seeding and the compromise for an unreachable pitch.

## Plan

| Session | Content | Output |
|---|---|---|
| S1 | Servo identification through `SafeArm`: step and sine tests per joint; delay, sag against pose and load, deadband, backlash; the feed-forward test from M1 | Servo model, compensation result |
| S2 | The kinematic error: touch points on an iPad grid, fit joint zero offsets. Tried and stopped (see S2) | Uncalibrated error measured; no offsets applied |
| S3 | Cameras: wrist-camera intrinsics (ChArUco); ZED 2 factory calibration check; ZED SDK vs raw UVC | Intrinsics in YAML |
| S4 | Hand-eye: eye-in-hand (wrist) and eye-to-hand (ZED 2) | `T_<to>_<from>` in YAML |
| S5 | Error budget and demo: click in the ZED image, the tip goes there; heat map over the workspace | `so101-budget`, `results/s5/` |
| S6 | Write-up | This README, [docs/DESIGN.md](docs/DESIGN.md), [docs/THEORY.md](docs/THEORY.md) |

## S1: servos (2026-11-06)

All S1 tables and the full discussion: [results/s1/README.md](results/s1/README.md).

S1a, one pose (`so101-servo`): every joint first moves 50-55 ms after a command and is halfway at about 70 ms.
At LeRobot's P = 16 every joint has a rest band of about +-0.4 deg, and against gravity the elbow stops 3.0 deg
short, the lift 1.7 deg. At P = 32 (the factory value) the gravity error halves (elbow 3.0 -> 1.55 deg) and the
band shrinks 2-4x, with no oscillation at rest and no temperature rise in a 4 min run. M2 runs at P = 32 from
S1b on (DECISIONS.md).

S1b, 16 poses (`so101-statics`): error (command - measured) = c * tau + side * (b + k |tau|) + o, with tau the
holding torque from the URDF masses and side = +1 from above, -1 from below. One compliance per joint
(1.65-2.14 deg/N m) leaves 0.05-0.09 deg RMS, about one encoder count (0.088 deg). The band grows with the
load. Test: the model fitted without payload, applied to a run with a 99.7 g box on the fixed jaw.

| Joint | RMS error | no-payload model | its mean residual | refit on both runs | c, both runs (deg/N m) |
|---|---:|---:|---:|---:|---:|
| shoulder_pan | 0.17 | 0.08 | +0.01 | 0.07 | - |
| shoulder_lift | 0.84 | 0.14 | +0.04 | 0.11 | 1.62 |
| elbow_flex | 0.91 | 0.21 | +0.14 | 0.11 | 1.79 |
| wrist_flex | 0.34 | 0.08 | +0.04 | 0.06 | 1.81 |
| wrist_roll | 0.16 | 0.06 | +0.01 | 0.06 | - |

S1c, feed-forward (`so101-track`): M1's circle (radius 3.6 cm, in the air) with four command variants, each
adding one part of the model, at 2 and 5 cm/s, twice. The model is the fit on both S1b runs
([results/s1/servo_model.json](results/s1/servo_model.json)). Tool positions are FK of the measured and target
joints, so this measures how well the servos follow; absolute accuracy is S2.

| Variant | Command | 2 cm/s median / max (mm) | 5 cm/s median / max (mm) | Predicted median (virtual servo) |
|---|---|---:|---:|---:|
| none | target (M1) | 2.0 / 5.4 | 3.8 / 6.8 | 2.3 / 4.6 |
| spring | + c tau + o | 2.0 / 4.1 | 4.2 / 5.5 | 2.4 / 4.8 |
| band | + side (b + k \|tau\|) | 1.4 / 2.5 | 3.5 / 4.6 | 1.6 / 4.1 |
| full | the above, 80 ms ahead | **0.6 / 1.8** | **0.7 / 1.7** | 0.2 / 0.5 |

With full compensation the error hardly depends on speed. The virtual servo in `so101-track plan` predicted the
ranking beforehand; the real arm matches it within 0.5 mm, except that "full" stays at 0.6-0.7 mm instead of
0.2-0.5. The 80 ms lead is slightly long: 65-70 ms would fit better (not run).

## S2: kinematic calibration, tried and stopped (2026-11-06)

Goal: fit the joint zero offsets so that FK matches the real tool. LeRobot's calibration takes each zero from
a hand-placed "middle" pose. `so101-touch` records the joint angles while a pointer touches the dots of a grid
shown on an iPad (5 cm pitch, exact pixels), then fits the offsets of shoulder_lift, elbow and wrist_flex, the
pointer tip and the grid placement by least squares. The pointer was a toothpick taped to the fixed jaw. Data:
`results/s2/` (all four runs, including the aborted ones).

| Run | Method | Touches | RMS / max, offsets 0 (mm) | RMS / max, fitted (mm) | Offsets lift / elbow / wrist (deg) | Pointer tip in the gripper frame (mm) |
|---|---|---:|---:|---:|---|---|
| 22:41 | limp arm, guided by hand | 27 | 8.1 / 14.6 | 3.8 / 10.3 | -1.5 +- 0.6 / -4.6 +- 0.8 / -2.2 +- 0.7 | [-11.0, -2.2, -118.6] |
| 23:09 | limp arm, guided by hand | 12 | 8.5 / 12.2 | 3.5 / 7.7 | -3.3 +- 0.9 / -6.1 +- 1.6 / -1.4 +- 1.0 | [-14.0, 0.2, -110.8] |
| 23:29 | teleop (leader arm), P = 32 | 2 | - | - | stopped | - |
| 23:34 | teleop (leader arm), P = 32 | 1 | - | - | stopped | - |

The uncalibrated arm is about 8 mm RMS off (max 12-15 mm) in the touched region (tool 25-35 cm out, on the
table), even with the pointer and the grid placement fitted in its favour. This agrees with M1's ruler check
(10 cm read as 8.66 cm).

The fit left 3.5-3.8 mm, against about 1 mm expected from the simulation in `so101-touch plan`; 2-2.7 mm of it
was vertical although the tip was on the glass. Adding link lengths, axis tilts or joint scales did not help
(3.8 -> 3.7 mm), so the residual is random per touch. The two hand runs disagree by about 2 deg on lift and
1.6 deg on elbow (about 1-2 standard errors), and the fitted pointer tip moved 8.7 mm between them, 7.8 mm of
it along the toothpick. The toothpick slid in its tape, and it can also move within a run, which no fit can
follow.

On a limp arm I had to hold the arm and push the last millimetres. The forces bend the printed parts and open
play that the encoders do not see. Teleoperation was meant to remove that (the follower holds itself at
P = 32, and the S1 servo model flags a push), but two attempts were stopped after 1-2 touches because the
toothpick still was not fixed firmly enough.

I stopped S2 there (DECISIONS.md, 2026-11-06). Nothing was written to the joint map at the time. With a cheap
printed arm, joints that settle anywhere within a 0.1-0.7 deg band (S1b) and a pointer that cannot be fixed
rigidly, the result would be offsets known to a degree or two and a model still several mm off. What it left
for the rest of M2:

- Absolute accuracy, uncalibrated: about 8 mm RMS, up to ~15 mm. The error budget (S5) uses this. Part of it is
  a smooth shift that a hand-eye calibration against this arm (S4) absorbs for camera-guided work, which is
  what M3 needs. There, repeatability (S1: about 0.1 deg per joint after the model, under 1 mm at the tip)
  matters more than absolute accuracy.
- Repeatability, from S1b's encoders (FK of the measured joints, so not counting flex the encoders do not
  see): the same pose reached the same way twice lands 0.2-0.4 mm apart (median; max 2-4 mm). Reached from
  opposite sides it lands 7 mm apart (median, up to 16-21 mm), and gravity sags the tip 3-5 mm (up to 12-17 mm
  stretched out or loaded). S1's model removes most of both: 0.6-0.7 mm on M1's circle (S1c).
- Later, in S4, the camera measured the zeros instead. The elbow was 7.3 deg off, and with that offset S2's
  touches drop from 8.1 / 8.5 to 4.3 / 4.7 mm RMS.
- If it is ever revisited: a rigid pointer (a printed tip screwed to the gripper, or the fixed jaw tip, whose
  position is in the mesh, 6.3 mm beyond the tool frame), teleoperation, or the camera measuring the arm (S4).

## S3: camera intrinsics (2026-11-07)

`so101-cam` shows an 8 x 5 ChArUco board (25 mm squares, pixel for pixel at 264 ppi; ruler-checked) on an
iPad, takes views automatically when the board is still and the pose is new, and calibrates with OpenCV
(5-parameter distortion). The ZED 2 is read over UVC (DECISIONS); its factory calibration was downloaded from
Stereolabs and compared. Reports: [wrist](results/s3/wrist_20261107_001917.md),
[ZED](results/s3/zed_20261107_002443.md); parameters: `results/s3/*_intrinsics.yaml`.

| Camera | Views | RMS / cross-validated (px) | fx, fy (px) | cx, cy (px) | Notes |
|---|---:|---|---|---|---|
| wrist (USB, 1280 x 720) | 21 | 0.23 / 0.24 | 732.0, 730.9 (+- 2.3) | 680.1, 339.9 | 82 x 52 deg; distortion up to ~50 px in the left corners |
| ZED left, own fit | 17 | 0.33 / 0.37 | 535.2, 535.2 (+- 2.0) | 638.0, 349.1 | |
| ZED left, factory | 17 | 0.43 on my views | 534.7, 534.9 | 638.1, 348.4 | |
| ZED right, own fit | 16 | 0.34 / 0.49 | 549.2, 549.2 (+- 4.5) | 654.3, 353.2 | fewer, partial views |
| ZED right, factory | 17 | 0.52 on my views | 534.0, 534.1 | 647.7, 354.2 | |

| ZED stereo | Baseline (mm) | 25 mm squares measured by triangulation |
|---|---:|---:|
| own fit | 122.8 | 25.01 mm |
| factory | 120.0 | 25.08 mm (+0.3 %) |

M2 uses the ZED's factory calibration. My left-eye fit agrees with it within 0.1 % in focal length and 1 px in
the centre. The factory parameters reproject my views almost as well as my own fit does on views it was not
fitted on (0.43 vs 0.37 px). Triangulating the board with the factory pair measures its 25 mm squares as
25.08 mm, so depth from the ZED is metric to about 0.3 % (the iPad's scale was checked with a ruler to about
0.5 %). My right-eye fit (fx 549, 3 sigma from the factory's 534) and baseline (122.8 mm) are less certain: in
many views the right eye saw the board only partly, near the image edge.

The wrist camera had no calibration before this: 0.23 px, and 0.24 px on views left out, so it does not
overfit. Its centre is 40 px right of the image centre, and its distortion moves the image corners by up to
~50 px, so undistorting matters near the edges. The left image corners had few board views: a bootstrap over
the views puts the ray direction there to ~14-21 px (1.5-3 deg), against ~1 px in the centre and 4-5 px at the
other edges. Enough for objects in front of the gripper; 5-6 more views in the left corners would fix it
(`so101-cam calibrate` merges folders).

The first real frames needed two detector fixes, refining missed markers and rejecting collinear corner sets
([DESIGN 5.4](docs/DESIGN.md#54-the-board-on-the-ipad-charuco-tools); a ZED view with 7 corners in a row and 1
below had wrecked the right eye's fit). In simulation, 15 views covering the whole image are as good as 30,
while views only in the centre are ~10x worse at the edges, where the distortion is extrapolated.

## S4: hand-eye and joint offsets (2026-11-07)

`so101-handeye run`: the iPad board lies still on the table. I pose the limp arm once over it, then the arm
moves itself through 8 small and 16-20 spread poses (collision-checked against the iPad) and the wrist camera
takes a view at each. Two runs, the iPad placed anew for each. `so101-handeye fit` fits one wrist camera in the
gripper (X), one board placement per run (Y), and joint zero offsets, to all corner pixels. Offset models are
compared on views left out (4-fold) and on a whole run left out (X and offsets from one run, only the board
refitted on the other). Report: [handeye_20261107_221446_x2](results/s4/handeye_20261107_221446_x2.md) (first
run alone: [handeye_20261107_215410](results/s4/handeye_20261107_215410.md)); parameters:
`results/s4/handeye.yaml`.

| Offsets fitted | Left-out run (px) | Board centre, camera vs FK: median / max (mm) | lift / elbow / wrist (deg) |
|---|---:|---|---|
| none | 19.4 | 8.5 / 15.0 | - |
| elbow | **4.7** | 1.5 / 3.9 | - / **-7.28 +- 0.11** / - |
| lift + elbow | 4.7 | 1.4 / 3.6 | +1.5 +- 0.9 / -8.1 +- 0.5 / - |
| lift + elbow + wrist | 4.7 | 1.3 / 3.4 | +1.0 +- 0.9 / -6.2 +- 0.7 / -1.7 +- 0.4 |

The elbow's zero is off by -7.3 deg, and one offset is enough. It predicts a run it was not fitted on 4x better
(19.4 -> 4.7 px). Lift and wrist_flex offsets do not predict better; they only trade against each other and
against the camera mount. Fitted per run they swung by up to 3 deg: the first run alone gave lift / elbow /
wrist +0.6 / -5.3 / -2.8, the second -0.2 / -7.1 / +0.4. LeRobot sets each zero from a pose judged by eye, so
errors of degrees are expected.

S2's touches confirm it with a different method on a different day. With the elbow offset fixed, refitting
only the pointer and the dot grid's placement, S2's hand-guided touches drop from 8.1 / 8.5 to 4.3 / 4.7 mm
RMS (two runs), and the error in distances between touched dots from 8.2 / 9.2 to 3.9 / 3.1 mm, close to the
~3.5 mm S2's own fits reached (the toothpick slipped). The table height also fits: board height minus the
measured iPad + case (11 mm) puts the table at -1.4 and -3.1 mm in the base frame; the URDF's base bottom is
at -2.4 mm.

Wrist camera in the gripper frame (X): [-4.0, 70.9, -3.3] mm, looking ~25 deg off the gripper axis. The ZED
(left eye) is at [38.6, 27.3, 38.7] cm in the base frame, looking down at ~63 deg, fitted to its views of both
placements (1.0 px). From each run alone it lands 8 mm and 1.3 deg apart, which moves a pixel's ray-table
point by 2.6 mm median (5 mm max) over the workspace. The tilt of a 20 x 12 cm board at 50 cm is weakly fixed
by one view; more placements (S5) tie it down. The pose holds until the ZED or the arm moves.

Usable views: 15 / 24 and 19 / 28. The jaws cover the lower centre of the wrist image (now in the pose
planner) and the iPad glass reflects the room at oblique views. The iPad must be dimmed (~50 %) or the ZED
saturates it.

The offset is written into so101-core's joint map (2026-11-07): `elbow_flex` offset -0.127077 rad, rest pose
shifted with it. `SafeArm` now also keeps the LeRobot reading inside the URDF range (the elbow's upper limit
drops from 91.8 to 84.5 deg). LeRobot's calibration and its recordings are unchanged. `so101-handeye` records
the joint map's offsets with each run and fits on the readings, so `handeye.yaml`'s offsets are always the
whole zero error. Checked by eye on the arm (`so101-zero run`): at the model's zero with the offset the forearm
is level, as the URDF has it (wrist axis +5 mm over the elbow axis); at LeRobot's zero (before the offset) it
points up, as predicted (+22 mm).

## S5: error over the workspace, and the click-to-point demo (2026-11-07)

`so101-budget run`: the iPad is put down at 5 places (outlines drawn in the ZED view). At each the ZED sees it
and the arm looks at it with the wrist camera from up to 5 poses, chosen at random over the joint ranges and
collision-checked. `so101-budget fit` puts each placement in the base frame through the wrist chain (S4's
camera and elbow offset), fits the ZED to all placements, and compares the ZED's ray-plane points with the
wrist chain's corners, each placement left out of the ZED fit. Record:
[budget_wide_20261107_225722](results/s5/budget_wide_20261107_225722.md),
[heat map](results/s5/heatmap_wide_20261107_225722.png).

The ZED is consistent. The distances between the 7 board placements (5 + S4's 2), measured by the ZED (PnP)
and by the arm (wrist chain), agree to 1.25 mm RMS (2.8 mm max, 21 pairs). The ZED sees every placement at the
same height to ~2 mm.

The arm is off away from where S4 calibrated it. Around S4's taught pose the wrist chain puts the board to
~1.5 mm, and the ZED's ray-plane points land within 1.7-2.1 mm of it on a placement left out. S5's views came
from far wider poses (shoulder_lift down to -93 deg, pan to 75 deg). There single views are off by up to 20 px
(~7 mm), every corner shifted the same way, and the left-out errors reach 5-9 mm (5.5 mm RMS over all). Two
placements seen from few poses had drifted 8-10 mm in height, so all fits now share one table height.

Models tried for the extra error (left-out-placement reprojection error, all 7 placements, shared table
height):

| Model | Left-out (px) |
|---|---:|
| elbow offset (as used) | 8.1 |
| lift, elbow, wrist_flex offsets | 7.7 |
| + upper arm and forearm lengths | no change |
| + joint compliance under gravity (deg per N m, lift/elbow/wrist) | 7.8-8.4 |
| + wrist_roll error from the camera's weight | 8.3 |
| + the camera tilting on its mount with gravity | 6.6 |

The joints feel stiff by hand under torque, and the wrist camera is fixed-focus. Only the camera-mount term
helps, and only partly; the worst placement stays at 14 px. Not resolved. The poses that show it (arm folded
far back, camera looking sideways) are not the ones used to grasp.

Budget for pointing (from the wide run, so pessimistic): ZED click 1 px 0.9 mm, ZED pose with the wrist chain
5.5 mm, arm kinematics 3.1 mm, servos compensated 1.1 mm (6.2 mm without S1's compensation); 6.5 mm total. Near
S4's region the first two are ~1 and ~2 mm.

Demo (`so101-budget point`): click a checker corner in the ZED view, and the fixed jaw's tip goes 1 cm above
it, servo-compensated. Two points on the iPad near S4's region: the joints put the tip within 0.6 mm of the
target, and by eye it was on the clicked corner. Not measured with a ruler. Moves between points are refused
when the straight joint path dips within 2 cm of the table (a lift between points would fix it).

The shaking I saw on the way to rest (`so101-park`): held still, at rest or standing up, no joint moves by one
encoder step (0.09 deg) in 6 s. Moving, the joints track within ~0.1-0.15 deg RMS. The only oscillation is the
shoulder at ~7 Hz, 0.1 deg, near rest, where gravity loads it with ~0.03 N m (the folded arm's centre of mass
sits over the shoulder axis). The forearm shaking seen by eye does not show in the encoders. It does not
affect the data, because all views are taken after the arm settles.

## Handed to M3 and M5

- Calibration: `results/s4/handeye.yaml` (wrist camera in the gripper, ZED in the base frame, the table's
  height, the offsets relative to LeRobot readings), the elbow offset in so101-core's joint map, and
  `results/s1/servo_model.json` for static compensation. How to use them:
  [docs/DESIGN.md](docs/DESIGN.md#8-how-later-repos-use-it).
- The ZED pose holds only for one setup. After a workspace change, `so101-handeye relocate` (added 2026-11-08
  for M3) locates it again. It teaches one pose over the board, takes 8 wrist views, fits the board with S4's
  camera mount and locates the ZED (FHD by default) into `results/relocate/<time>.yaml`. Checked on S4's own
  captures: the board within 0.7 mm of the full fit; the ZED from one placement within 4-9 mm and 0.5-1.2 deg
  of the two-placement pose, which moves table points in a 20 x 15 cm region by 0.7-1.1 mm median (max
  1.9 mm). Used on 2026-11-09 in the rebuilt workspace (light box, backdrop): 6 wrist views, 4.16 px, table at
  -2.4 mm ([results/relocate/20261109_214800.yaml](results/relocate/20261109_214800.yaml)). M3 plans FHD per
  eye and a fixed crop.
- Far poses are several mm off (S5). Keep camera-guided motion in the working region, or measure the error
  there (re-run S5 with working poses only: gripper down, 15-25 cm from the board).
- Open from M1: cold-start IK seeding; the compromise when the asked pitch is unreachable.
- Small: the demo refuses moves that dip near the table (lift between points); the shoulder's 0.1 deg wobble
  near rest (a standing park pose is ready in `so101-park`); the wrist camera's left image corners are weakly
  calibrated.

## Reproduce

```bash
uv sync --extra hw                       # always with hw: a plain sync removes LeRobot and breaks cv2.aruco
uv run pytest                            # 44 tests, no hardware
export SO101_CONFIG_DIR=~/code/mine/so101-core/config

# S1 servos (powered)
uv run so101-servo run --p 32 && uv run so101-servo analyze results/s1/servo_<time>.npz
uv run so101-statics run && uv run so101-statics analyze results/s1/statics_<time>.npz
uv run so101-track model && uv run so101-track run && uv run so101-track analyze results/s1/track_<time>.npz
# S3 cameras (board: tools/ipad_charuco.html on the iPad)
uv run so101-cam capture wrist && uv run so101-cam calibrate captures/s3/wrist_<time>
# S4 hand-eye (powered; the iPad flat on the table, ~50 % brightness)
uv run so101-handeye zed-view
uv run so101-handeye run
uv run so101-handeye fit captures/s4/<run1> captures/s4/<run2> --stack-mm 11
# S5 budget and demo (powered)
uv run so101-budget plan && uv run so101-budget run
uv run so101-budget fit captures/s5/<time> captures/s4/<run1> captures/s4/<run2> --stack-mm 11
uv run so101-budget point
```

Powered commands print a plan and preflight, ask for `yes` before torque and for Enter before releasing it,
so run them in a terminal next to the arm. Every subcommand has `--help`; `plan` subcommands need no hardware.

## Hardware

- The SO-101 follower and leader, as in M0/M1 (device paths in so101-core's git-ignored `config/devices.yaml`).
- ZED 2 on a fixed mount, read as a plain UVC stereo camera (2 x 1280 x 720 at 30 fps), factory calibration.
  Its view shows the room, so raw images stay in the git-ignored `captures/`.
- Wrist camera (USB, 1280 x 720 MJPG, fixed focus) on the gripper (configured as `wrist`).
- iPad Pro 11" (264 ppi, in a flat case; 11 mm with the case) showing the ChArUco board pixel for pixel.

## Design, theory and decisions

- How the code is built, data flow, rejected alternatives: [docs/DESIGN.md](docs/DESIGN.md).
- The theory (servo model, feed-forward, identifiability, camera model, hand-eye, ray-plane, error budget,
  model choice by held-out data): [docs/THEORY.md](docs/THEORY.md).
- The dated decision log: [DECISIONS.md](DECISIONS.md).
