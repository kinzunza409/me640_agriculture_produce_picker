# produce_picker_eval

Ground-truth pose measurement for evaluating the Husky/Kinova state
estimator (the EKF in `d435i_localization`). A stationary, off-robot webcam
watches a rigid multi-face ArUco cube bolted to the Husky chassis plus a
planar 4x4 ArUco grid array (16 markers, docs/ee_aruco_array.jpeg -- not a
ChArUco board) on the Kinova end-effector, and solves an independent,
memoryless pose every frame -- no EKF/filtering in this package, so the
result is an uncorrelated reference for the estimator under test. Full
design rationale and data contracts: `docs/eval_package_prompt.md` (referred
to below as "the task doc"); this README is the operator-facing "how do I
actually run this" companion, not a restatement of the design.

This document assumes you are already inside the devcontainer, with

```bash
source /opt/ros/jazzy/setup.bash
source /project/ros_ws/install/setup.bash
```

---

## 1. One-time hardware setup (task doc §8, summarised)

Rough order, roughly one working day:

0. **Print everything first** (§2 below). Printing, spray-mounting to
   foam-core, and glue-drying is wall-clock time; start it first and let it
   overlap with the rest of this section.
2. **Mount the camera**: tripod, elevated **~1.7-2 m**, angled down
   **30-40°** (aim 35°), working distance **~2.3-3 m** to the cube. This
   elevation is load-bearing, not cosmetic -- it's what keeps the cube's top
   face (the thing that breaks the planar flip ambiguity) detectable at
   every yaw. **Verify the top-face marker actually detects** from the
   mounted position before proceeding. Add a work light -- short exposure
   needs light.
3. **Lock exposure, focus, and white balance** via `v4l2-ctl` (§3 below) and
   **verify every lock by reading it back**. Set focus once, by eye, so that
   *both* the calibration board at ~0.7 m and the cube at ~3 m are crisp at
   the same slider value -- do not compute this, verify visually, then never
   touch the slider again for the rest of the session (calibration and
   operation must share the exact same focus setting or the intrinsics are
   invalid).
4. Assemble the cube; **caliper every marker edge** and update
   `config/targets.yaml`'s `marker_length_m` fields with the measured
   values, not the nominal print sizes (a 1% print-scale error is a 1% range
   bias on every pose this package ever produces). Do the same for the EE
   grid array's `marker_length_m`/`marker_separation_m`, and **confirm the
   array's actual per-marker ids** against `ee_tag.first_marker_id` -- the
   current value is an unverified placeholder (see `docs/eval_handoff.md`
   item 1), not read off the physical panel.
5. Run intrinsic calibration (§4 below) at the exact resolution/pixel format
   you intend to run at.
6. Constellation capture: robot stationary, cube in frame, spin the robot in
   place through many yaw angles (~400 frames), then run the constellation
   bundle adjustment (§4 below).
7. Record an eval bag while driving at moderate speed (`eval.launch.py`, §5
   below).
8. Check the bag is usable (§6 below), then run `pose_eval.py` against it
   (§7 below).

See the task doc's §8 for the full step-by-step and §2 for why the geometry
(cube size, elevation, marker dictionaries) is what it is.

---

## 2. Generating and printing ArUco targets (`make_targets.py`)

```bash
ros2 run produce_picker_eval make_targets \
    --targets config/targets.yaml --out targets_output
```

Both args are optional (`--targets` defaults to the installed
`config/targets.yaml`, `--out` to `<package>/targets_output`). Reads
`targets.yaml` and writes one PDF per printed target, each **2 pages** (2
copies — §5 WP0: "mounting mistakes happen and reprinting mid-build costs
wall-clock time"), at exact physical scale, with a caliper-verifiable ruler
fiducial and a "print at 100%" warning on every sheet:

| File | Contents |
|---|---|
| `calibration_board.pdf` | **currently broken** — the calibration board is an ArUco grid array, not ChArUco, but `make_targets.py`'s generator still expects the old ChArUco keys and will `KeyError` (the physical board is already printed and does not need regenerating, so this hasn't been fixed — see `docs/calibration_handoff.md`) |
| `robot_tags.pdf` | the 3 cube faces (front/left/top), packed onto shared sheet(s), each a full white sheet with its marker centred |
| `ee_array.pdf` | the EE grid array -- `markers_x` x `markers_y` individual markers on one shared white backing, spaced `marker_separation_m` apart (docs/ee_aruco_array.jpeg; NOT a ChArUco board) |

**Print at 100% / actual size — never "fit to page."** After printing,
measure the ruler fiducial (and, separately, the calibration board's
squares across ≥10 of them) with calipers and update `targets.yaml`'s
`marker_length_m`/`square_length_m` fields with the **measured**, not
nominal, values — a 1% print-scale error is a 1% range bias on every pose
this package ever produces (see §1 step 4).

---

## 3. Locking the camera: exact `v4l2-ctl` commands

**Do this before every launch of `webcam_aruco.launch.py` / `eval.launch.py`
for a session that must match a prior calibration.** `usb_cam`'s own
lock-related ROS params (`autofocus`, `autoexposure`, `auto_white_balance`,
and their `focus`/`exposure`/`white_balance` value params) were confirmed
this session to **silently fail to apply** on this camera: `usb_cam` targets
older UVC control names (`exposure_auto`, `exposure_absolute`, `focus_auto`,
`white_balance_temperature_auto`) than what this camera's V4L2 driver
actually exposes. Setting those ROS params produces no error -- the values
just never reach the hardware. So lock the camera directly with `v4l2-ctl`,
and always read back to confirm, the same "set then assert it stuck"
discipline the task doc's §5 (WP1, `calib_capture.py`) already requires.

Device numbering (`/dev/videoN`) is **not stable across replug** -- always
resolve the camera by its by-id path:

```bash
ls /dev/v4l/by-id/
# e.g. /dev/v4l/by-id/usb-SunplusIT_Inc_Streaming_Webcam_JML20201021V1-video-index0
DEV=/dev/v4l/by-id/usb-SunplusIT_Inc_Streaming_Webcam_JML20201021V1-video-index0
```

**FOCUS is handled automatically now, not manually.** A mismatched focus
doesn't just look slightly off -- it silently invalidates the calibrated
intrinsics -- so this is no longer a "remember to run a command" step:
`webcam_aruco.launch.py`/`eval.launch.py` re-lock focus themselves at every
launch (see the `focus_absolute` launch arg, §4 below), reading the value
back from `config/camera_info.npz` by default -- i.e. whatever
`calib_capture.py --focus-absolute` locked during intrinsic calibration is
what every later launch automatically re-applies, with no operator action
required. This was added after `focus_automatic_continuous` was found reset
back to *on* mid-session following a USB replug, despite having been
explicitly disabled earlier -- a manual pre-launch step can't protect
against that resetting silently before the *next* launch, but re-asserting
it at every launch does. You still have to determine the right numeric value
once, by eye (adjust `focus_absolute` until *both* the ~0.7 m calibration
board and the ~3 m cube are crisp -- see §1 step 2 -- at exactly the
resolution/mode you'll run at), and pass it to `calib_capture.py` via
`--focus-absolute` (§4 below) so it gets recorded; nothing can automate
picking the number itself.

EXPOSURE and WHITE BALANCE are still manual -- unlike focus, they're about
lighting, not optics, so they don't invalidate a calibration if they drift
session to session, only image quality:

```bash
# auto_exposure menu on this camera has NO 0/disabled option: 1=Manual,
# 3=Aperture Priority. Use 1 (Manual) then set an explicit short exposure
# (short exposure = less motion blur; see task doc §9 item 4).
v4l2-ctl -d "$DEV" --set-ctrl=auto_exposure=1
v4l2-ctl -d "$DEV" --set-ctrl=exposure_time_absolute=<VALUE>

# Disable auto white balance.
v4l2-ctl -d "$DEV" --set-ctrl=white_balance_automatic=0

# Read back and eyeball both values above -- confirm they actually stuck:
v4l2-ctl -d "$DEV" --list-ctrls
```

`calib_capture.py` also locks these two (and disables continuous autofocus)
internally via `lock_camera_controls()` regardless of `--focus-absolute` --
this section's commands matter for the **live launch-file path** specifically,
since `webcam_aruco.launch.py`/`eval.launch.py` still pass exposure/white-balance
through to `usb_cam`'s unreliable params rather than actively re-locking them
the way they now do for focus.

---

## 4. Intrinsic calibration and constellation bundle adjustment

**The calibration board is a plain grid array, not ChArUco.**
`docs/calibration_charuco.jpeg` shows the actual physical board: a 6x6 grid
of individual markers with small black squares only at grid-line
intersections (print registration marks, not chessboard corners) -- every
cell holds a full marker, none are inset into a bigger checkerboard square.
Measured: `marker_length_m=0.088` (8.8cm, marker border-to-border),
`marker_separation_m=0.0264` (2.64cm gap between markers), 36 markers
total. **`board_dictionary: DICT_APRILTAG_36h11`, not any ArUco `DICT_*`**
(see `config/targets.yaml`'s `calibration_board` block) -- confirmed by
directly decoding all 36 markers off `docs/calibration_charuco.jpeg` and
`docs/calibration_board_close.jpeg`. It has a 6x6 data-bit grid like an
ArUco `DICT_6X6_*` marker, which is why it looks the same at a glance, but
it's a different codebook with a different border convention: detection
needs `cv2.aruco.DetectorParameters_create().markerBorderBits = 2` (ArUco's
default of 1 finds zero markers, silently, with this family -- both
`calib_capture.py` and any ad-hoc detection script against this board must
set it). **The ID layout is column-major, not row-major**: ids 0-5 fill the
first (leftmost) column top-to-bottom, ids 6-11 the second column, etc. --
confirmed by checking per-marker pixel centroids against both photos
(`board_object_points()` in `calib_solve.py` implements this; don't "fix" it
back to row-major). `first_marker_id: 0` is confirmed correct (both photos
decode a clean, gapless 0-35).

**Calibrate once.** A camera's intrinsics only change if the lens, focus,
or mount changes -- there's no reason to re-run this every session.
`calib_solve` refuses to overwrite an existing `--out-yaml` unless you pass
`--force`, specifically so this doesn't happen by habit. Once you have a
good calibration, **commit `config/camera_info.yaml` and
`config/camera_info.npz`** (they are not gitignored) so every future
session just reuses them -- re-run capture+solve only after a real lens/
focus/mount change, or if diagnostics later reveal the original run was
bad.

Two-stage intrinsic calibration (deliberately split -- you will re-solve
several times without wanting to re-capture):

```bash
ros2 run produce_picker_eval calib_capture \
    --device "$DEV" --width 1920 --height 1080 --fourcc MJPG \
    --focus-absolute <VALUE> --out calib_captures
# Live ArUco-marker overlay + coverage tracker. Capture 40-60 accepted
# frames; markers must reach all four image corners, ±30-45° tilt both
# axes, varied range, some in-plane roll. --width/--height/--fourcc MUST
# match what you intend to run at -- intrinsics are resolution/mode-specific.
# --focus-absolute <VALUE>: find this by eye first (adjust until both the
# ~0.7 m board and ~3 m cube are crisp, see §1 step 2/§3), then pass it here
# -- this locks the camera to it AND records it into every capture, so
# calib_solve.py carries it into camera_info.npz and the launch files can
# automatically re-lock to the exact same value at rosbag time (§3, §5).
# Omitting this flag still works but leaves focus unverified and unrecorded.
```

**How to physically hold the board.** Handheld, not mounted -- one person
holds the board in front of the stationary tripod camera and moves it
through varied poses; the camera stays put (matches §1 step 2's mounted
position, which is what you're actually calibrating for). There's no
shutter button: the tool auto-accepts a frame the instant it's sharp,
sufficiently different from every already-accepted pose (`--min-rot-deg`/
`--min-trans-m`), and has enough marker corners in view (`--min-corners`).
Practically: move slowly and pause for a beat (~1s) at each new
position/tilt/distance -- motion blur during the pause is what
`--sharpness-thresh` rejects, and the live overlay's on-screen status line
tells you why a frame *didn't* get accepted (`blurred`, `too similar to an
accepted pose`, `only N markers`) so you can correct in real time. Watch the
coverage grid, not just the accepted count -- deliberately sweep the board
so its corners visit all four corners of the camera's frame (near, far,
each tilt axis), since a fine RMS from 60 frames clustered in the centre
still produces garbage distortion coefficients at the image periphery (the
exact failure mode `CoverageGrid` exists to catch). Keep going past 40 if
coverage is still red/patchy at the edges; stop once both the accepted
count and the coverage fraction look good.

Other `calib_capture` gate/tuning args (all optional, shown with their
defaults — see `--help` for the full list): `--min-corners 8` (reject a
frame below this many detected-marker corner points, 4 per marker),
`--min-rot-deg 15.0` / `--min-trans-m 0.15` (pose-novelty gate — reject a
frame too similar to an already-accepted one, since near-duplicate views
constrain nothing), `--sharpness-thresh 50.0` (variance-of-Laplacian floor,
rejects motion blur), `--max-frames 60`, `--headless` (no live preview
window).

```bash
ros2 run produce_picker_eval calib_solve \
    --captures calib_captures --out-yaml config/camera_info.yaml \
    --out-npz config/camera_info.npz --out-plots calib_diagnostics
# Expect overall RMS < 0.3 px; > 2.0 px means stop and diagnose -- see
# calib_diagnostics/ below, not just the RMS number (task doc §5 WP1;
# stop threshold raised from 1.0 to 2.0 px on 2026-07-31, see
# docs/calibration_handoff.md). Refuses to write output above that
# threshold at all (pass --allow-bad-rms to force it through) and refuses
# to run if config/camera_info.yaml already exists -- pass --force to
# intentionally recalibrate (see "Calibrate once" above).
```

`calib_diagnostics/` (the deliverable, per §5 WP1 — not just the RMS
number):

| File | What to look for |
|---|---|
| `per_image_rms_hist.png` | a long tail ⇒ drop those frames, re-solve |
| `residual_vector_field.png` | **the one that catches real problems** — radial/systematic structure ⇒ the distortion model is under-fitting; RMS alone hides this |
| `parameter_sigma.png` | whether `fx/fy/cx/cy` are actually constrained by the capture, not just fit |

**`config/camera_info.yaml` does not exist in this repo until you run the
above on real hardware captures.** `webcam_aruco.launch.py`'s
`camera_info_url` launch argument points at this file by default; until it
exists, pass `camera_info_url:=file:///path/to/somewhere/else.yaml` or
expect `usb_cam`/downstream consumers to complain about missing/invalid
calibration. This is expected, not a bug -- do not fabricate a placeholder
calibration file. Once it does exist (see "Calibrate once" above), commit
it -- don't let it silently rot as an untracked local file.

Constellation bundle adjustment (needs the cube built, measured, and a
capture of the stationary robot spinning in place with the cube in frame --
see §1 steps 4/6):

```bash
ros2 run produce_picker_eval calibrate_constellation \
    --detections <detections_cache.json> --camera-info config/camera_info.npz \
    --out config/constellation.yaml
    # optional: --fixed-face front (default) --loss soft_l1 (default) --f-scale 1.0 (default)
```

(See `calibrate_constellation.py`'s module docstring for the detection-cache
JSON schema it expects.) **`config/constellation.yaml` likewise does not
exist until this has been run on real hardware data.**
`ground_truth_pose_node`'s `constellation_yaml` param (and this package's
launch files) default to the installed `config/constellation.yaml` -- again,
expected to be missing until this step happens, not a bug to fix in
software.

---

## 5. Launching

There is **one** pose-solving node, `ground_truth_pose_node` (merged from
what used to be two separate nodes, `chassis_pose_node`/`ee_pose_node`, on
explicit direction to keep ground-truth pose solving in one place for a
human to read/maintain -- see that node's module docstring). It always
publishes both `/eval/chassis_pose` and `/eval/ee_pose`, whichever of the
cube/EE tag is actually visible in a given frame -- there is no "chassis
only" mode, and none is needed: if the EE tag isn't in frame (e.g. while
just checking camera framing/focus), `/eval/ee_pose` simply publishes
nothing for those frames, exactly like `/eval/chassis_pose` does when the
cube isn't visible.

**Camera setup / tuning** (driver + detector + ground truth, no recording --
e.g. while checking framing/focus/exposure):

```bash
ros2 launch produce_picker_eval webcam_aruco.launch.py
```

**Full recorded eval run** (identical node graph, plus by default a
`ros2 bag record`):

```bash
ros2 launch produce_picker_eval eval.launch.py
```

Both accept `video_device_by_id`, `image_width`, `image_height`,
`framerate`, `pixel_format`, `camera_info_url`, `targets_yaml`,
`constellation_yaml`, `world_t_camera`, `cube_t_base_link`,
`ee_tag_t_ee_frame`, `focus_absolute` (actively re-locked at every launch,
defaults to whatever `calib_capture.py` locked -- see §3), the remaining
manual camera-lock passthrough args (`autofocus`, `focus`, `autoexposure`,
`exposure`, `auto_white_balance`, `white_balance` -- see the warning in §3:
lock exposure/white-balance via `v4l2-ctl` first, these usb_cam params are
best-effort only), and `debug_view` (default `false`) -- the full parameter
set is identical between the two files now, since they launch the same node
graph.
`eval.launch.py` additionally accepts `record_bag` (default `true`),
`bag_output_dir` (default `/tmp/produce_picker_eval_bags` -- **this is
container-local and does not survive a devcontainer recreate** per this
project's own `CLAUDE.md`; point it at something durable, e.g. a path under
the bind-mounted workspace, for any eval run whose data you want to keep),
and `bag_name`.

**Viewing the live ArUco overlay** (`debug_view:=true`): opens an
`rqt_image_view` window on `/eval/detections`' companion topic,
`/eval/debug_image` -- marker outlines, IDs, and per-marker reprojection
error, plus pose axes for any marker whose physical size is known from
`targets.yaml` (cube faces, EE grid array). `aruco_detector` only
computes and publishes that image while something is actually subscribed to
it (drawing is not free), so `debug_view:=true` is what turns it on -- with
`debug_view:=false` (the default) the topic exists but nothing is ever
published on it. Requires a display (X11/Wayland forwarding into the
container) to actually show a window; if there isn't one, subscribe to
`/eval/debug_image` yourself with whatever viewer you do have (or
`ros2 topic echo`/`ros2 bag record` it) -- launching the pipeline with
`debug_view:=false` and pointing your own tool at that topic works exactly
the same way, since it's the subscriber that turns the drawing on, not this
launch argument specifically.

```bash
ros2 launch produce_picker_eval webcam_aruco.launch.py debug_view:=true
```

**Naming a bag run** (`eval.launch.py` only): `bag_name` defaults to `''`,
which auto-names the bag `eval_bag_<launch-time timestamp>` under
`bag_output_dir` so back-to-back runs never collide. Set it explicitly for a
memorable name, e.g.:

```bash
ros2 launch produce_picker_eval eval.launch.py bag_name:=trial3
# -> <bag_output_dir>/trial3, no timestamp appended
```

`ros2 bag record` refuses to overwrite an existing directory, so reusing a
`bag_name` across runs fails loudly rather than silently clobbering data --
that's `ros2 bag`'s own behavior, not something this package adds.

List all declared arguments without starting anything:

```bash
ros2 launch produce_picker_eval webcam_aruco.launch.py --show-args
ros2 launch produce_picker_eval eval.launch.py --show-args
```

`world_t_camera` is used for both the chassis and EE branches inside
`ground_truth_pose_node` -- it's physically the same stationary-camera-in-
world extrinsic either way, so there is only ever one copy of it to keep in
sync (there's only one node now, so this is somewhat automatic, but the
argument name/shape is called out here since it matters for anyone scripting
around these launch files). `world_t_camera`, `cube_t_base_link`, and
`ee_tag_t_ee_frame` all default to identity: they are placeholders pending,
respectively, a world-frame calibration, the cube-mount-offset
calibration, and the EE-tag-mount-offset calibration (task doc §2), none of
which are built by this package. Do not treat identity as "no offset" -- it
means "not yet calibrated." Floor tags (the task doc's proposed
world-frame calibration route) were dropped by user decision -- this
package is chassis cube + EE grid array only, so `world_t_camera` has no
implemented calibration route at all right now; see `docs/eval_handoff.md`.

`eval.launch.py`'s `record_bag` default captures:
`/eval/detections`, `/eval/chassis_pose`, `/eval/ee_pose`,
`/odometry/filtered`, `/imu/data`, `/tf`, `/tf_static` into a timestamped
subdirectory of `bag_output_dir`. `/imu/data` is the madgwick-filtered IMU
topic `d435i_localization`'s `ekf.yaml` itself fuses (confirmed by reading
`d435i_localization/launch/bringup.launch.py`: default namespace is empty
and that topic is never remapped there), so recording it lets `pose_eval.py`
cross-check against the same signal the estimator actually consumed.

**Interpretation note:** the task doc's acceptance criteria pin down
`webcam_aruco.launch.py`'s exact scope as "driver + detector + chassis pose."
Since chassis and EE ground truth now share one node (see above),
`webcam_aruco.launch.py` publishes `/eval/ee_pose` too, as a side effect of
running that node at all -- not because this file's scope grew, but because
there's no longer a separate node to gate it behind. `eval.launch.py`'s only
remaining job is the optional bag recording; it launches the identical node
graph.

---

## 6. Checking a recorded bag is usable before running `pose_eval.py`

```bash
ros2 run produce_picker_eval bag_health_check <path/to/bag_dir>
```

Requires `/eval/chassis_pose`, `/eval/ee_pose`, and `/odometry/filtered` to
each have enough messages (`--min-messages`, default 30) spanning the
recording (`--coverage-tolerance-s`, default 2.0s), with no NaN/Inf values,
no non-unit quaternions, no non-increasing timestamps, and no
implausible consecutive-sample jump (an implied-velocity check --
`--max-linear-speed-mps`/`--max-angular-speed-dps`, defaults 5.0 m/s /
720 deg/s -- tune these to your rig's actual top speed). Every metric is
printed with its actual value next to the threshold it was checked against,
whether it passed or not. `/imu/data`, `/tf`, `/tf_static`, and
`/eval/detections` are reported for visibility only and never fail the bag,
since whether they're actually populated depends on the robot's own
localization/arm stack running alongside `eval.launch.py`, which this
package doesn't launch or guarantee.

Exits 0 if usable, 1 if not -- run `--help` for the full flag list.

**Note:** there is no separate "estimated EE pose" topic anywhere in this
workspace (nothing under `ros_ws/src` publishes the arm's own belief about
its end-effector pose), so this only checks the estimator's *chassis*
belief (`/odometry/filtered`) against ground truth, not an estimated EE
pose. `/eval/ee_pose` here is ground truth only, cross-checked for its own
internal sanity (coverage/NaN/jumps), not against any robot-side estimate.

---

## 7. Running `pose_eval.py` against a recorded bag

```bash
ros2 run produce_picker_eval pose_eval <path/to/bag_dir> \
    --truth-topic /eval/chassis_pose \
    --est-topic /odometry/filtered \
    --out pose_eval_output
```

This computes ATE/RPE with Umeyama alignment, **estimates the camera↔robot
time offset as a free parameter** (report it -- webcam timestamp lag is a
real, expected finding, not a nuisance to explain away), and writes
trajectory-overlay / error-vs-time / error-vs-speed plots to `--out`. Offline
only, by design (task doc §5 WP5) -- re-run it against the same bag as often
as you like without touching the robot.

---

## 8. `/eval/ee_pose` design note

`/eval/ee_pose` publishes **one honest, memoryless pose per frame** at least
one EE grid-array marker is detected -- no averaging or temporal smoothing
across frames. This is deliberate, per explicit direction this session:
averaging would hide real small movement/drift while the arm nominally holds
a fixed pose, which is exactly the kind of thing this package exists to make
visible. If you want a smoothed trajectory for presentation, compute it
offline (e.g. an RTS smoother) as a clearly-labelled derived product -- never
as what gets published live.

Its covariance is **derived from the pose solve's own Jacobian** (the same
Gauss-Newton-approximation approach the chassis solve uses -- large on the
depth/orientation channels, small on lateral position, matching the physical
reality that any purely planar target -- the EE array included, however wide
-- gives good lateral precision and comparatively poor depth/attitude
precision), not a hardcoded constant. The array's wider baseline than the
old single-marker design tightens this covariance substantially as more of
the 16 markers come into frame, but does not change which channels are weak
-- see `docs/eval_handoff.md` item 1. Any downstream analysis of
`/eval/ee_pose` should weight/trust samples by this covariance rather than
assume uniform confidence across frames or across the depth/orientation vs.
lateral channels.

---

## 9. Not yet built

The **arm-base → chassis hand-eye (`AX=XB`) extrinsic calibration** the task
doc calls a worthwhile bonus for WP4 (observing the cube and EE tag
simultaneously while the arm sweeps, to solve the mount extrinsic that would
otherwise only come from hand-measuring CAD) is **not implemented** by
anything in this package. Do not assume it happened silently -- if you need
that extrinsic, it still has to be built.
