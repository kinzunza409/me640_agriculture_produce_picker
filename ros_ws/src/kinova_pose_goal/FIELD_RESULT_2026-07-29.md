# Husky3 + Gen3 field result — 2026-07-29

## Outcome

Today established a reliable USB3 IMU pipeline and corrected the Kortex Servo
tip-frame mismatch. A corrected yaw-invariant reanalysis of the complete tilt
bag shows substantial roll/pitch stabilization, but a short follow-up run is
still required because the operator reported suspicious motion and the later
14:00 trials were not recorded.

## Confirmed progress

- D435i: USB 3.20 at 5000 Mbit/s after changing the cable.
- Raw and fused IMU: about 200 Hz; observed max gap about 0.012–0.021 s.
- Correct Jazzy Kortex tip: `end_effector_link`.
- Tracker: one latched target and about 50 Hz continuous pose commands.
- Static enable: Servo status only 0, no visible jump, maximum joint change
  about 0.00061 rad.
- Safety shutdown completed after the trial.

## Physical tilt evidence

Bag:

```text
/project/ros_ws/bags/tilt_usb3_fixed_20260729_013241
```

Metrics:

| Metric | Result |
|---|---:|
| Chassis tilt RMS | 3.97 deg |
| End-effector roll/pitch tilt RMS | 1.44 deg |
| Tilt RMS ratio | 0.362 (63.8% reduction) |
| End-effector roll RMS | 0.15 deg |
| End-effector pitch RMS | 1.43 deg |
| Command-to-end-effector orientation RMS | 1.28 deg |
| Command-to-end-effector position RMS | 21.84 mm |
| Pose command rate | 50.0 Hz |
| Servo status codes | 0 only |
| Target messages | 1 |

Interpretation: after removing common world yaw, the recorded end-effector
roll/pitch motion was only 36.2% of chassis roll/pitch motion. The old 12.60 deg
number was not a tilt metric. This bag therefore supports the intended
compensation direction and passes the tilt-reduction, command-rate, status,
one-target, and orientation-tracking gates. It narrowly misses the 20 mm
position gate at 21.84 mm, and the operator's visual observation still needs a
second, explicitly labelled left/right tilt trial.

The 14:00 follow-up launches produced no new bag. Their logs show that the
camera/IMU pipeline received data and stayed alive until Ctrl-C, while the
Kortex controller reported frequent 1000 Hz loop overruns. MoveIt and
`ros2_control_node` then segfaulted during shutdown, not before it. Kernel logs
also show repeated D435i UVC re-enumeration during the final run. Without a bag,
the exact instant at which the visible response changed cannot be reconstructed.

## Tomorrow's minimal plan

1. Deploy and rebuild only `kinova_pose_goal` with the updated diagnostics and
   recorder helper.
2. Confirm exactly one RealSense owner, continuous fused IMU, and the physical
   sign gate while the tracker is disabled.
3. Start the recorder helper and require `BAG_RECORDING_READY` before capture or
   enable.
4. Pass the static enable gate with status 0 and no initial jump.
5. Record one bounded 60–90 s trial while documenting which Husky side is
   lifted by 2–3 deg.
6. Require `BAG_COMPLETE` and a readable `ros2 bag info` result before leaving.

Pass criteria: one target, 40–60 Hz pose commands, Servo status only 0, no
initial jump or oscillation, and end-effector world-orientation change at most
50% of the chassis orientation change.

## Safe shutdown state

The test container was stopped and the Gen3 driver connection was closed. The
persistent Husky bridge address `192.168.1.100/24` is intentional and remains in
place for Gen3 connectivity.
