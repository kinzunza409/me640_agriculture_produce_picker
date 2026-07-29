# Husky3 + Gen3 real target-frame test (ROS 2 Jazzy)

This is the minimum field procedure for the baseline goal: while Husky3 drives
slowly across rough terrain, `end_effector_link` follows vehicle translation
and yaw but remains level against D435i-measured chassis roll/pitch. The target
PoseStamped is captured and published once.

## 0. Safety and ownership

- clear the test lane and keep one operator at the physical e-stop;
- arm green, no red fault, and no person inside arm reach;
- Home may be used if it completes normally, the arm remains green, and Servo
  reports code 0; otherwise select a collision-free posture manually;
- stop immediately on oscillation, collision warning, Servo code 2, TF/IMU
  loss, red arm state, or unexpected base motion;
- the commands below never change the Gen3 IP;
- `192.168.1.100/24` on Husky `br0` is persistent and must not be deleted.

## 1. Transfer without pushing GitHub

After the local branch is committed, create a bundle in WSL:

```bash
cd /root/me640_agriculture_produce_picker_hardware
git bundle create /tmp/jazzy-real-target-tracking.bundle \
  feature/jazzy-real-target-tracking
scp /tmp/jazzy-real-target-tracking.bundle \
  robot@129.97.71.92:/tmp/
```

On the Husky host, keep its existing checkout untouched. Clone the bundle into
an independent directory; this also avoids permissions on the shared repo's
`.git/worktrees` directory:

```bash
git clone \
  --branch feature/jazzy-real-target-tracking \
  --single-branch \
  /tmp/jazzy-real-target-tracking.bundle \
  /home/robot/projects/me640_kinova_hwtest_20260728

cd /home/robot/projects/me640_kinova_hwtest_20260728
HUSKY_JAZZY_IMAGE=me640-jazzy-minimal:kinova-hwtest \
HUSKY_JAZZY_CONTAINER=kinova-hwtest \
./scripts/husky_deploy.sh
```

The deploy script builds and enters Jazzy minimal. It does not run colcon.

## 2. Build once inside `kinova-hwtest`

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

For every later container terminal:

```bash
docker exec -it kinova-hwtest bash
source /opt/ros/jazzy/setup.bash
source /opt/kinova_kortex/setup.bash
source /opt/realsense_ws/install/setup.bash
source /project/ros_ws/install_kinova_hw/setup.bash
```

## 3. Host read-only gate

Run outside Docker:

```bash
ip route get 192.168.1.10
timeout 3 bash -c '</dev/tcp/192.168.1.10/10000' \
  && echo KORTEX_PORT_REACHABLE \
  || echo KORTEX_PORT_UNREACHABLE
sudo ss -ntp | grep 192.168.1.10 || echo NO_EXISTING_KINOVA_CONNECTION
lsusb | grep -E '8086:0b3a|RealSense' || echo D435I_NOT_FOUND
lsusb -t
```

Continue only with a direct `br0` route, reachable port, D435i present, and no
unexpected Kinova client. The D435i must appear at `5000M` or faster. A `480M`
device is USB 2 and fails this gate.

## 4. Terminal 1 — Gen3 driver and MoveIt

Inside `kinova-hwtest`:

```bash
ros2 launch \
  kinova_gen3_7dof_robotiq_2f_85_moveit_config \
  robot.launch.py \
  robot_ip:=192.168.1.10 \
  use_fake_hardware:=false \
  use_internal_bus_gripper_comm:=true \
  launch_rviz:=false
```

Do not continue on driver, ros2_control, controller, MoveIt, or Kortex errors.

## 5. Terminal 2 — real stabilization pipeline

Keep the Husky stationary and approximately level during the first 60 IMU
samples:

```bash
ros2 launch kinova_pose_goal hardware_local_stability.launch.py \
  robot_ip:=192.168.1.10 \
  camera_yaw:=0.0 \
  enable_heave_compensation:=false
```

This launch is safe at startup: the tracker remains disabled.

The stabilization controller is not active yet. It becomes active only after
the explicit `/kinova_pose_tracker/set_enabled` request in Terminal 4 succeeds.

The RealSense log must report USB 3.x. Stop and reconnect the camera with a USB
3 cable/port if it reports `Device USB type: 2.1` or reduced performance.

## 6. Terminal 3 — pre-motion gates and recording

```bash
timeout 5 ros2 topic echo /joint_states --once >/dev/null && echo JOINTS_OK
timeout 5 ros2 topic echo /camera/camera/imu --once >/dev/null && echo RAW_IMU_OK
timeout 5 ros2 topic echo /imu/data --once >/dev/null && echo ORIENTATION_OK
timeout 8 ros2 run tf2_ros tf2_echo base_link end_effector_link
timeout 8 ros2 run tf2_ros tf2_echo base_link stabilized_target_frame
timeout 8 ros2 topic hz /camera/camera/imu
timeout 8 ros2 topic hz /imu/data
```

Both IMU streams must average at least 50 Hz with a maximum gap below 0.1 s.
Do not capture or enable while `imu_target_frame` reports stale IMU output.

If the arm is close to singularity, manually place it in a safe posture using
Kortex Web. A previously successful non-singular posture was approximately:

```text
[0.000, 0.262, -3.142, -2.269, 0.000, 0.960, 1.571] rad
```

Start the bag before capture:

```bash
mkdir -p /project/ros_ws/bags
BAG=/project/ros_ws/bags/hardware_local_stability_$(date +%Y%m%d_%H%M%S)
echo "$BAG"
timeout --signal=INT 120 ros2 bag record -o "$BAG" \
  /imu/data \
  /tf \
  /tf_static \
  /kinova/target_pose \
  /kinova/target_frame_compensation \
  /servo_node/pose_target_cmds \
  /servo_node/status \
  /husky3/platform/odom
```

This reduced topic set contains everything used by the report. The recorder
stops cleanly after 120 seconds so a forgotten terminal cannot grow forever.
Use Terminal 4 for capture and the test immediately after recording starts.

## 7. Terminal 4 — one capture and explicit enable

```bash
ros2 service call /servo_node/switch_command_type \
  moveit_msgs/srv/ServoCommandType '{command_type: 2}'

ros2 service call /imu_target_frame/capture_current_target \
  std_srvs/srv/Trigger '{}'

timeout 3 ros2 topic echo /kinova/target_pose --once \
  --qos-reliability reliable \
  --qos-durability transient_local

ros2 service call /kinova_pose_tracker/set_enabled \
  std_srvs/srv/SetBool '{data: true}'

timeout 5 ros2 topic echo /servo_node/status --once
timeout 5 ros2 topic hz /servo_node/pose_target_cmds
```

The command-type request only selects Servo pose mode, and capture only stores
the one-shot target. Continuous stabilization starts when `set_enabled` returns
`pose tracking enabled`; that request unpauses Servo and enables 50 Hz command
publication.

Capture must return `success=True`, target echo must show one valid
`PoseStamped`, and enable must return `pose tracking enabled`. Do not proceed if
any gate fails. In particular, `no valid pose target has been received` means
tracking remains disabled and no arm command is being published.

Required before driving: every service succeeds, Servo status is code 0, the
command rate is 40–60 Hz, and the arm does not jump.

## 8. Minimal flat gate — 4 cm

```bash
ros2 run husky_hardware_tests straight_drive_test --ros-args \
  -p cmd_vel_topic:=/husky3/cmd_vel \
  -p message_type:=twist_stamped \
  -p speed:=0.02 \
  -p duration:=2.0
```

If motion is smooth and status remains code 0, proceed directly to rough
terrain. Do not add extra motion tests.

## 9. Rough-terrain gate — about 1 m

```bash
ros2 run husky_hardware_tests straight_drive_test --ros-args \
  -p cmd_vel_topic:=/husky3/cmd_vel \
  -p message_type:=twist_stamped \
  -p speed:=0.02 \
  -p duration:=50.0
```

The test assumes the route will not cause arm self-collision. One operator
watches the arm and one watches the lane/e-stop.

## 10. Stop and analyze

First stop base motion (Ctrl-C on the drive command sends repeated zero
commands), then disable and pause the arm:

```bash
ros2 service call /kinova_pose_tracker/set_enabled \
  std_srvs/srv/SetBool '{data: false}'
ros2 service call /servo_node/pause_servo \
  std_srvs/srv/SetBool '{data: true}'
timeout 1 ros2 topic pub -r 20 /husky3/cmd_vel \
  geometry_msgs/msg/TwistStamped \
  "{header: {frame_id: 'base_link'}, twist: {linear: {x: 0.0}, angular: {z: 0.0}}}"
```

Stop bag recording with Ctrl-C, then run (replace the bag path):

```bash
ros2 run kinova_pose_goal hardware_stability_report \
  "$BAG" \
  --expected-travel 1.0 \
  --travel-tolerance 0.2 \
  --output "${BAG}_report.json"
```

Baseline acceptance:

- travel 0.8–1.2 m;
- exactly one captured target;
- command rate 40–60 Hz and maximum gap below 0.2 s;
- Servo status codes only `{0}`;
- tracking RMS at most 20 mm and 5 degrees;
- end-effector world tilt RMS at most 3 degrees;
- when chassis tilt RMS is at least 1 degree, end-effector tilt RMS is at most
  50% of chassis tilt RMS;
- no visible jump, oscillation, collision, red state, or joint spike.

Independent chassis heave is not a first-pass acceptance gate. Do not enable
the bounded IMU-only Z estimator until the roll/pitch baseline passes.

## 11. Leave Husky3 safe for others

Exit the container and run on the host:

```bash
docker stop kinova-hwtest
docker ps
sudo ss -ntp | grep 192.168.1.10 || echo NONE
ip -4 addr show br0
```

Expected: no running test container, no Kinova TCP connection, and the
persistent `192.168.1.100/24` address still present on `br0`.
