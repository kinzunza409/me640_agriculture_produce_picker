# Handoff: RViz pitch fix (Issue 2) + Issue 1 still blocked

- **Date:** 2026-07-29
- **Branch:** `fix/imu-estimation`
- **Written from:** laptop `linux-gpu` container — **no robot access**.
- **Status:** Issue 2 patched but **UNVALIDATED**. Issue 1 still blocked, but with
  one new offline finding that may explain it outright (see §3).

---

## 1. What changed

Implemented **Option B** from the previous handoff (distinct child frame), not Option A.

| File | Change |
|---|---|
| `config/ekf.yaml` | added `base_link_output_frame: base_link_imu` |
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

### Fail-safe note

`imu_pose_relay` uses an **allowlist** (`include_child_frames: ['base_link_imu']`),
not a denylist. If `base_link_output_frame` turns out not to take effect, the EKF
keeps publishing `odom -> base_link` on the global `/tf` and the relay simply drops
it. Symptom would be a **missing** `base_link_imu` axis — never a tug-of-war on the
platform's `odom -> base_link`. Failure is visible and harmless.

---

## 2. MUST DO BEFORE ANYTHING ELSE — rebuild

The executable was renamed, so a stale `install/` now fails **loudly**
(`executable not found: tf_relay`) rather than silently running old code:

```bash
cd /project/ros_ws && colcon build --symlink-install --packages-select d435i_localization
```

Run this **in both containers** — the robot's and the laptop's. See §3 for why this
is not optional.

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
| `base_link_output_frame` is honoured by robot_localization on Jazzy | **UNVERIFIED** — fails safe (§1), check via §5.1 |
| The patch actually makes pitch visible in RViz | **UNVERIFIED** — needs robot |
| husky3's `install/` is stale too | **UNKNOWN** — laptop-only evidence |
| Anything about Issue 1's root cause | **UNCHANGED / BLOCKED** |
