# Handoff: RViz pitch fix (Issue 2) + Issue 1 still blocked

- **Date:** 2026-07-29
- **Branch:** `fix/imu-estimation`
- **Written from:** laptop `linux-gpu` container — **no robot access**.
- **Status:** Issue 2 patched and **FUNCTIONALLY VALIDATED on the laptop** against a
  synthetic IMU (see §1a). What remains unproven is only whether the *real* D435i
  chain produces pitch. Issue 1 still blocked, plus a new offline finding (§3).

---

## 1. What changed

Implemented **Option B** from the previous handoff (distinct child frame), not Option A.

| File | Change |
|---|---|
| `config/ekf.yaml` | added `base_link_frame_output: base_link_imu` |
| `d435i_localization/tf_relay.py` | **new**, replaces `tf_static_relay.py`; adds dynamic-tf mode + frame allowlist |
| `d435i_localization/tf_static_relay.py` | **deleted** (superseded) |
| `setup.py` | entry point `tf_static_relay` → `tf_relay` |
| `launch/odom_viz.launch.py` | new `imu_pose_relay` node; new `dynamic_tf_source` arg |
| `launch/bringup.launch.py` | comment only — the ekf_node collision note was stale |
| `rviz/odom_viz.rviz` | new `base_link_imu` axis; all axis sizes reduced |

The D435i EKF now publishes `odom -> base_link_imu` instead of `odom -> base_link`,
so it no longer collides with the platform EKF. `imu_pose_relay` copies that one edge
from the global `/tf` onto `/husky3/tf`, where RViz can see it.

### Why Option B and not Option A

**Option A as written in the previous handoff would have broken position display.**
`ekf.yaml` fuses no translation at all — `imu0_config` has all three position rows,
all three linear-velocity rows and all three acceleration rows set `false`, and
`odom0` is still commented out. The filter therefore has *zero* observations of
x/y/z and never estimates them. Its `odom -> base_link` translation is exactly
(0,0,0) forever.

Pointing RViz at the global `/tf` (Option A) would have rendered a correctly-pitched
Husky pinned to the origin that never drives anywhere — trading one wrong display for
another. Option B keeps the platform EKF as the pose authority (real position) and
imports only the D435i's attitude.

**This is the one substantive correction to the previous handoff's analysis.** Its
root-cause finding — that RViz's `('/tf','tf')` remapping is why D435i pitch never
reaches the display — was verified correct.

### How to read the new axis in RViz

`base_link_imu` **does not track the robot's position** — it sits permanently on
odom's origin, because of the above. It is an *attitude indicator*:

- Robot level → `base_link_imu` triad sits exactly on top of the `odom` triad.
- Robot nose-up → `base_link_imu` visibly tilts away from `odom`.

odom being a known-level reference right beside it is what makes this readable.

Axis sizes were rescaled to the A200's ~0.99 m length: odom 0.75 m / r=0.025,
base_link and base_link_imu 0.5 m / r=0.02 (same size on purpose — they are meant to
be compared), target_frame 0.4 m / r=0.015. The old 1.0 m / r=0.05 odom triad swamped
the robot model.

### ⚠️ THE PARAMETER NAME IS A TRAP

It is **`base_link_frame_output`**, NOT `base_link_output_frame`.

robot_localization's own C++ member is called `base_link_output_frame_id_` and
`ros_filter.hpp:591-597` documents it under that name, so the obvious guess is
wrong — the two words are transposed in the actual ROS parameter.

**Getting it wrong fails completely silently.** rclcpp does not warn about unknown
keys in a params file; the node just ignores it, keeps publishing
`odom -> base_link`, and starts fighting the platform EKF. This was hit for real
while writing this patch: the first attempt used `base_link_output_frame`, the
build succeeded, the node started clean with zero warnings, and
`/odometry/filtered` still came back with `child_frame_id: base_link`.

Diagnosis that actually works — ask the live node, since a wrong name shows up as
"Parameter not set" while a right one echoes the value:

```bash
ros2 param get /ekf_filter_node base_link_frame_output   # expect: base_link_imu
ros2 param list /ekf_filter_node | grep base_link        # ground truth
```

One extra constraint, from the validation string embedded in `librl_lib.so`:
*"If using a base_link_frame_output values, it must not match the map_frame or
odom_frame."* `base_link_imu` vs `odom` is fine.

### 1a. Validation actually performed (laptop, linux-gpu)

The viz half of this patch runs on the laptop, so it was built and tested here
rather than handed over unproven. An `ekf_node` was run on an **isolated graph**
(`ROS_DOMAIN_ID` 43-46, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, discovery-server
vars unset) so nothing could touch husky3, fed by a synthetic `/imu/data` holding a
constant **0.30 rad (17.19°) nose-up pitch**.

| Check | Result |
|---|---|
| `base_link_frame_output` as the node sees it | `base_link_imu` ✅ |
| `/odometry/filtered` `child_frame_id` | `base_link_imu` ✅ |
| tf `odom -> base_link_imu` rotation | RPY `[0.000, 0.300, 0.000]` — exact ✅ |
| tf `odom -> base_link_imu` translation | `[0.000, 0.000, 0.000]` ✅ (confirms the no-translation claim above) |
| old edge `odom -> base_link` | gone — "frame does not exist" ✅ |
| `tf_relay` dynamic mode | `/tf` → `/husky3/tf` delivered ✅ |
| `tf_relay` allowlist | source carried `odom->base_link`, `odom->base_link_imu`, `base_link->camera_link`, `odom->target_frame`; **only `odom->base_link_imu` was relayed** ✅ |
| `tf_relay` latched mode (regression) | 3 separate latched inputs accumulated into ONE message for a late-joining subscriber, `top_plate_link` excluded ✅ |

Not covered by any of this: whether the real D435i + madgwick chain actually
produces pitch on the robot. That is still §5.3's job.

### 1b. Stage 2 — wheel odometry fused (2026-07-29)

`ekf.yaml` now fuses `odom0` alongside the IMU, so this filter estimates a real
pose instead of attitude only:

- `odom0: odom/wheel`, remapped by `bringup.launch.py` to
  `/husky3/platform/odom` via the new **`wheel_odom_topic`** launch argument.
- **Velocities only** (`vx`, `vy`). No pose field is fused, which makes this
  filter completely independent of the platform EKF's odom origin — a velocity
  is origin-free, so none of the reset_platform_odom mess can leak in. This
  filter's odom origin is simply wherever it started, every launch.
- `vy` is fused deliberately: Husky is differential drive so vy is genuinely ~0,
  and that measured zero is a free non-holonomic constraint against lateral drift.
- **Wheel yaw rate is NOT fused** (diverges from the original Stage 2 sketch).
  Encoder yaw on a skid-steer is slip-contaminated, and this robot works loose
  ground. The D435i gyro already owns all three angular rates. Flip index 11
  back to `true` if yaw looks noisy on the gyro alone.
- Linear acceleration stays off. odom0 would now bound the double integration,
  but wheel odometry measures velocity directly, so differentiating MEMS accel
  for the same quantity only adds noise.

Validated live on the laptop, fake IMU at pitch 0.30 rad plus fake wheel odom at
vx = 0.50 m/s:

| Check | Result |
|---|---|
| position advances | x: 2.222 → 8.957 → 14.737 ✅ |
| rate is correct | ~0.48 m/s = 0.5·cos(0.30) ✅ |
| lateral constraint | y = 0.000 throughout ✅ |
| pitch preserved | 0.300 rad, stable ✅ |
| pitch→z coupling | z = −tan(0.30)·x ✅ (driving along a tilted body axis) |

### ⚠️ PITCH SIGN CONVENTION

ROS FLU (x forward, y left, z up) rotates about **+y = left**, so by the
right-hand rule **positive pitch is NOSE-DOWN**. `R_y(θ)` maps the nose `(1,0,0)`
to `(cosθ, 0, −sinθ)`.

So when you tilt husky3 physically **nose-up**, expect `tf2_echo` to report a
**negative** pitch. Do not read a minus sign as a bug or an inverted axis.
(§1a's tables label 0.30 rad as "nose-up"; that labeling is wrong, the numbers
and conclusions are not.)

### 1c. Architecture flip — d435i_localization is now the pose authority

Stage 2 made bringup's EKF a real pose estimator, so it took over `odom ->
base_link` and RViz now renders **the robot model and odom from this package**.

- `ekf.yaml`: `base_link_frame_output` **removed** — the filter publishes
  `odom -> base_link` directly on the global `/tf`.
- `odom_viz.launch.py`: **bridge direction inverted.** RViz's `('/tf','tf')`
  remappings are gone, so it listens to the global tree. Two relays now import
  the platform's tree *into* global:
  - `platform_static_relay`: `/husky3/tf_static` → `/tf_static`, excluding `top_plate_link`
  - `platform_links_relay`: `/husky3/tf` → `/tf`, excluding **`base_link`**
- RViz stays inside `PushRosNamespace` regardless, because the RobotModel's
  `Description Topic` is the relative `robot_description` and must still resolve
  to `/husky3/robot_description`.
- The `base_link_imu` axis display is removed; `base_link` *is* this estimate now.

**The `base_link` exclusion is the entire safety property.** The platform EKF
keeps running and keeps publishing its own `odom -> base_link`; the relay drops
it at the boundary. **You do not need to kill the platform EKF for this to work.**

Verified live with a deliberately competing platform publisher (level pose,
x=99.0) running against bringup's EKF (pitch 0.30):

| Check | Result |
|---|---|
| `/tf` `odom -> base_link` observed pitches | **`[0.3]` only** ✅ — platform's 0.0 never appeared |
| `base_link -> front_left_wheel_link` imported | ✅ wheels still render |
| `/tf_static` | `base_link -> chassis_link` only; `top_plate_link` dropped ✅ |

**Regression to accept:** there is no fallback any more. Previously the platform
EKF supplied `odom -> base_link` and the robot always drew. Now if bringup's
`ekf_filter_node` is down or starved, RViz shows **no robot at all**. That is
intentional — a visibly missing robot beats one silently drawn from the wrong
filter — but it does mean "no robot in RViz" is now a bringup-side diagnosis.

### Fail-safe note

`imu_pose_relay` uses an **allowlist** (`include_child_frames: ['base_link_imu']`),
not a denylist. If `base_link_frame_output` ever stops taking effect — a typo, a
version change — the EKF keeps publishing `odom -> base_link` on the global `/tf`
and the relay simply drops it. Symptom would be a **missing** `base_link_imu` axis,
never a tug-of-war on the platform's `odom -> base_link`. Failure is visible and
harmless. This is not theoretical: the allowlist was tested against exactly that
regression (§1a, last-but-one row) and held.

---

## 2. MUST DO BEFORE ANYTHING ELSE — rebuild

The executable was renamed, so a stale `install/` now fails **loudly**
(`executable not found: tf_relay`) rather than silently running old code:

```bash
cd /project/ros_ws && colcon build --symlink-install --packages-select d435i_localization
```

**The laptop's `linux-gpu` container was already rebuilt and tested as part of this
work** (§1a) — its `install/` is current as of 2026-07-29, and the stale
`tf_static_relay` executable left behind by the rename was deleted.

**The robot's `jazzy-minimal` container has NOT been touched and is still unbuilt.**
`ekf.yaml` and `bringup.launch.py` are the two changed files that run there, and
`ekf.yaml` is the one carrying the whole fix — without a rebuild on husky3, the
D435i EKF keeps publishing `odom -> base_link` and nothing improves. See §3 for why
`git pull` alone is not enough.

---

## 3. NEW FINDING (Issue 1) — the deploy path never rebuilds the workspace

Offline-provable, and a plausible complete explanation for "the odom reset does nothing":

- `.gitignore` line 3 ignores `install/`. It is **per-machine**, never shared via git.
- `scripts/husky_deploy.sh` bind-mounts the repo (`-v "$REPO_ROOT":/project`) and
  builds the *image*, but **never runs `colcon build` on `/project/ros_ws`**.
  The Dockerfile's `colcon build` targets in-image packages; the jazzy-minimal
  Dockerfile has no `COPY`, so it cannot see `/project` at build time.
  `README.md:399` states this outright: *"It does not run `colcon build` for you"*.
- **On this laptop the installed tree is measurably stale**, still holding the
  pre-`fca5ff2` camera extrinsics:

  | | installed (stale) | source (current) |
  |---|---|---|
  | `camera_x` | `-0.2794` (rear-facing) | `0.2794` (front-facing) |
  | `camera_z` | `-0.2196` | `0.0254` |
  | `camera_yaw` | `3.14159…` (π) | `0.0` |

  `install/.../reset_platform_odom.py` is likewise stale (pre-`sys.exit`).

`ros2 launch` resolves the launch file out of `install/share/`, so a robot checkout
in this state runs the **old** launch file no matter what `git log` says.

**=> Before drawing any conclusion from a robot-side test, confirm the robot's
`install/` is current.** A `git pull` alone does not update it. This is
unconfirmed *for husky3* — I can only see the laptop's tree — but the mechanism is
machine-independent and the laptop demonstrates it happening in practice.

If husky3 was stale, note the camera was configured **rear-facing (yaw = π)**, which
inverts the sign of reported pitch. That would not produce *zero* pitch, so it does
not explain Issue 2 — but it does mean any past pitch observation is suspect.

---

## 4. Issue 1 — still blocked, unchanged

The set_pose hypotheses (platform EKF `two_d_mode`, absolute wheel-odom fusion
defeating `set_pose`) could not be closed. Nothing about them was changed.
The previous handoff's "BLOCKED — requires robot access" command list still stands
in full; run it **after** §2's rebuild.

---

## 5. Validation checklist for the robot-side session

```bash
# 0. Rebuild BOTH containers first (§2). Non-negotiable.

# 1. Confirm the EKF actually honoured base_link_output_frame.
#    Expect base_link_imu, NOT base_link:
ros2 topic echo /odometry/filtered --once --field child_frame_id

# 2. Confirm the edge exists on the global tree:
ros2 run tf2_ros tf2_echo odom base_link_imu

# 3. PHYSICALLY TILT the robot nose-up and re-run (2).
#    Pitch should change. If it stays 0, the fault is upstream in the
#    madgwick/D435i chain and Issue 2's analysis changes completely:
ros2 topic echo /imu/data --once      # madgwick orientation quaternion
ros2 topic hz  /camera/camera/imu     # still never positively captured

# 4. Laptop side: launch odom_viz and confirm the relay logs
#    "Relaying dynamic transforms: /tf -> /husky3/tf" and
#    "Only relaying child frames: ['base_link_imu']".
#    Then confirm the base_link_imu triad tilts with the robot while the
#    RobotModel keeps driving normally (that combination is the whole point).
```

---

## 6. Confidence table

| Claim | Status |
|---|---|
| RViz's `('/tf','tf')` remap is why D435i pitch never reached it | **VERIFIED** (source) |
| `ekf.yaml` fuses no position/velocity → Option A would pin robot at origin | **VERIFIED** (source) |
| Laptop's `install/` is stale vs `src/` | **VERIFIED** (diff, §3) |
| `husky_deploy.sh` never rebuilds `/project/ros_ws` | **VERIFIED** (script + README:399) |
| New code is syntactically valid, YAML parses, no dangling refs | **VERIFIED** (checked offline) |
| Param is `base_link_frame_output`, not `base_link_output_frame` | **VERIFIED** — live `ros2 param list` (§1a) |
| `base_link_frame_output` is honoured on Jazzy, tf + odom msg both | **VERIFIED** — live test (§1a) |
| D435i EKF publishes real pitch and zero translation | **VERIFIED** — live, synthetic IMU (§1a) |
| `tf_relay` dynamic mode, allowlist and latched accumulation work | **VERIFIED** — live (§1a) |
| The real D435i/madgwick chain produces pitch at all | **UNVERIFIED** — needs robot, §5.3 |
| End-to-end pitch visible in RViz against the live robot | **UNVERIFIED** — needs robot |
| husky3's `install/` is stale too | **UNKNOWN** — laptop-only evidence |
| Anything about Issue 1's root cause | **UNCHANGED / BLOCKED** |
