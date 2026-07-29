# kinova_pose_goal

ROS 2 Jazzy continuous pose tracking for the Husky3-mounted Kinova Gen3.

The production contract is one `geometry_msgs/msg/PoseStamped` on
`/kinova/target_pose`. The pose may be published once; reliable,
transient-local QoS retains it. While explicitly enabled, the tracker uses the
latest TF and sends a refreshed absolute-pose command to MoveIt Servo at 50 Hz.
It does not repeatedly plan point-to-point trajectories.

## Local rough-terrain stabilization

Kyle's `d435i_localization` package provides the tested D435i IMU source. Its
existing `target_frame` is fixed under `odom`, which is appropriate for a
world-fixed target but would eventually exceed arm reach while the Husky
drives. This package therefore keeps that frame unchanged and publishes a
separate `stabilized_target_frame` under the Kinova planning `base_link`:

- Husky translation and yaw are followed;
- measured roll and pitch are cancelled;
- a current end-effector pose is captured once in that frame;
- independent low-frequency chassis heave is not claimed from IMU data alone.

The first hardware test keeps experimental heave compensation disabled.
Roll/pitch-induced end-effector Z motion is still corrected through the rigid
arm geometry.

## Interfaces and safety

- target: `/kinova/target_pose`
- pose command: `/servo_node/pose_target_cmds`
- enable: `/kinova_pose_tracker/set_enabled`
- capture: `/imu_target_frame/capture_current_target`
- recalibrate: `/imu_target_frame/recalibrate`
- Servo status: `/servo_node/status`
- diagnostic correction: `/kinova/target_frame_compensation`
- public controlled frame: `end_effector_link`
- official MoveIt Servo tip: `bracelet_link`

The fixed `bracelet_link -> end_effector_link` tool transform is removed before
commands are sent to MoveIt Servo. Tracking starts disabled. Invalid or stale
TF, stale joints/status, discontinuities, singularity, collision, invalid Servo
status, or joint bounds latch a fault, stop commands, and request a smooth
Servo pause. Recovery requires valid TF samples and an explicit enable call.
The node logs arm failures; it does not stop the Husky.

## Build in jazzy-minimal

The image contains pinned official Kortex API/driver binaries, MoveIt Servo,
Kyle's RSUSB RealSense stack, and the released Jazzy Kinova MoveIt config.

```bash
cd /project/ros_ws
source /opt/ros/jazzy/setup.bash
source /opt/kinova_kortex/setup.bash
source /opt/realsense_ws/install/setup.bash

colcon --log-base log_kinova_hw build \
  --build-base build_kinova_hw \
  --install-base install_kinova_hw \
  --packages-select d435i_localization kinova_pose_goal husky_hardware_tests

source install_kinova_hw/setup.bash
```

Do not reuse Humble `build`, `install`, or `log` directories.

## Launch ownership

Start the official Kortex robot/ros2_control launch in one terminal. In another:

```bash
ros2 launch kinova_pose_goal hardware_local_stability.launch.py \
  robot_ip:=192.168.1.10 \
  camera_yaw:=0.0 \
  enable_heave_compensation:=false
```

This unified launch starts Kyle's D435i IMU-only source, Madgwick, the
`stabilized_target_frame`, MoveIt Servo, and the disabled pose tracker. It does
not move the arm or Husky. The provisional camera yaw is zero relative to the
Kinova base because both devices are mounted approximately pi radians from
Husky forward; override the launch argument if measurement shows otherwise.

See `QUICK_HARDWARE_TEST.md` for the time-limited field card. See
`HARDWARE_TEST.md` for the complete deployment, movement, recording, stop,
analysis, and cleanup procedure.
