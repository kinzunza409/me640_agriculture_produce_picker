# Husky3 + Gen3 快速 rough-terrain 实测卡

目标是在有限使用时间内验证：Husky3 产生 roll/pitch 时，
`end_effector_link` 通过 Gen3 反向调整，明显比车体稳定。

如果当天没有时间布置完整路线，完成第 8 节的静态单侧倾斜测试即可获得第一组
真实硬件证据。第 9–10 节的平地和 rough-terrain 行驶测试可在时间允许时继续。

这是一份快速现场流程。完整记录和量化验收仍以 `HARDWARE_TEST.md` 为准。

## 0. 场地和障碍（约 5 分钟）

- 必须有一人始终守在 Husky 和 Gen3 的物理急停旁。
- 不要使用松散、空心、可能突然塌陷的完整纸箱。
- 优先使用压平的瓦楞纸板、橡胶垫或低矮木板，使用胶带固定，确保不会被
  轮胎卷入。
- 第一次障碍高度建议 10–20 mm，不要一开始使用高台阶。
- 先在单侧轮迹放置障碍产生 roll；之后可在左右轮迹前后错开放置，同时产生
  温和的 roll/pitch。
- 障碍段约 0.4–0.6 m，前后各保留至少 0.3 m 平地。
- 清空机械臂和车体周围，确认没有线缆可能被轮胎或关节拉扯。
- Gen3 保持绿灯。可以使用已经确认能够正常完成的 Home，也可以用 Kortex Web
  选择远离奇异点和自碰撞的弯曲姿态。姿态完成后再次确认机械臂为绿灯。

建议同时拍摄包含 Husky 车体、障碍和 Gen3 末端的侧前方视频。在末端固定
轻质平板或贴明显的水平标记，可以让补偿效果更容易看出，但不要放液体。

## 1. 如果代码尚未传到 Husky3

在 Windows PowerShell 执行：

```powershell
wsl -d Ubuntu-20.04 -- bash -lc "
scp /tmp/jazzy-real-target-tracking.bundle \
  robot@129.97.71.92:/tmp/
"
```

SSH 进入 Husky3 后执行。使用独立 clone，避免现有共享仓库的 `.git/worktrees`
权限问题：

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

第一次构建镜像可能需要较长时间；同一镜像再次构建通常会使用缓存。如果代码、
镜像和 worktree 已存在，直接进入第 2 节。

## 2. 进入容器并构建（只需一次）

如果不在容器中，在 Husky3 host 执行：

```bash
docker exec -it kinova-hwtest bash
```

在容器中执行：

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

后续每个容器终端都先执行：

```bash
source /opt/ros/jazzy/setup.bash
source /opt/kinova_kortex/setup.bash
source /opt/realsense_ws/install/setup.bash
source /project/ros_ws/install_kinova_hw/setup.bash
```

## 3. 最少 host 检查（约 1 分钟）

在 Husky3 host、不是 Docker 容器中执行：

```bash
ip route get 192.168.1.10
timeout 3 bash -c '</dev/tcp/192.168.1.10/10000' \
  && echo KORTEX_PORT_REACHABLE \
  || echo KORTEX_PORT_UNREACHABLE
lsusb | grep -E '8086:0b3a|RealSense' || echo D435I_NOT_FOUND
lsusb -t
sudo ss -ntp | grep 192.168.1.10 || echo NO_EXISTING_KINOVA_CONNECTION
```

只在以下条件全部成立时继续：

- 路由通过 `br0` 直接连接 Gen3；
- 输出 `KORTEX_PORT_REACHABLE`；
- 能看到 D435i；
- D435i 位于 USB 3 总线并显示 `5000M` 或更高；`480M` 是 USB 2，禁止继续；
- 没有其他人正在连接或控制 Gen3。

不要删除 Husky3 上持久使用的 `192.168.1.100/24` 地址。

## 4. 终端 1：启动真实 Gen3

```bash
ros2 launch \
  kinova_gen3_7dof_robotiq_2f_85_moveit_config \
  robot.launch.py \
  robot_ip:=192.168.1.10 \
  use_fake_hardware:=false \
  use_internal_bus_gripper_comm:=true \
  launch_rviz:=false
```

出现 Kortex、`ros2_control`、controller 或 MoveIt error 时停止，不进行运动。

## 5. 终端 2：启动稳定控制管线

保持 Husky 静止且近似水平，让前 60 个 IMU 样本完成校准：

```bash
ros2 launch kinova_pose_goal hardware_local_stability.launch.py \
  robot_ip:=192.168.1.10 \
  camera_yaw:=0.0 \
  enable_heave_compensation:=false
```

此时 tracker 默认关闭，不会主动移动机械臂。

本步骤只是启动所需节点和数据链路，末端稳定尚未启用。

观察 RealSense 启动日志。必须显示 USB 3.x；如果出现：

```text
Device USB type: 2.1
Reduced performance is expected
```

立即停止本终端，将 D435i 改接 Husky 的 USB 3 端口并使用 USB 3 数据线。当前
Husky 的 USB 3 root hub 显示为 `Bus 002 ... 10000M`；D435i 应出现在该高速
总线，而不是 `Bus 001 ... 480M`。

## 6. 终端 3：数据质量门槛和限时录包

```bash
timeout 5 ros2 topic echo /joint_states --once >/dev/null && echo JOINTS_OK
timeout 5 ros2 topic echo /camera/camera/imu --once >/dev/null && echo RAW_IMU_OK
timeout 5 ros2 topic echo /imu/data --once >/dev/null && echo ORIENTATION_OK
timeout 8 ros2 run tf2_ros tf2_echo base_link stabilized_target_frame
timeout 8 ros2 topic hz /camera/camera/imu
timeout 8 ros2 topic hz /imu/data
```

必须同时满足：

- raw 和 fused IMU 平均频率至少 50 Hz；
- `max` 间隔小于 0.1 s；
- Terminal 2 不持续出现 `No accepted IMU output`；
- TF 有输出且 Husky 静止时保持稳定。

不满足时禁止 capture/enable。修复后才开始 60 秒自动停止的精简录包：

```bash
mkdir -p /project/ros_ws/bags
BAG=/project/ros_ws/bags/quick_stability_$(date +%Y%m%d_%H%M%S)
echo "$BAG"

timeout --signal=INT 60 ros2 bag record -o "$BAG" \
  /imu/data \
  /tf \
  /tf_static \
  /kinova/target_pose \
  /kinova/target_frame_compensation \
  /servo_node/pose_target_cmds \
  /servo_node/status \
  /husky3/platform/odom
```

精简包不录 raw IMU 和 `/joint_states`；分析脚本使用 fused IMU、TF、target、
Servo 命令/状态和 odometry。即使忘记 Ctrl-C，也会在 60 秒后用 SIGINT 正常
生成 metadata 并停止。

## 7. 终端 4：捕获一次目标并启用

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

三条控制命令的作用分别是：

1. `switch_command_type` 只让 MoveIt Servo 接受绝对 Pose 指令，不启动运动；
2. `capture_current_target` 只捕获并发布一次当前末端目标，不启动运动；
3. `/kinova_pose_tracker/set_enabled {data: true}` 成功返回
   `pose tracking enabled` 时，才解除 Servo pause，并开始以 50 Hz 更新末端目标。

因此，**末端稳定从第三条服务成功返回时正式启动**。

强制门槛：

- capture 必须返回 `success=True`；
- target echo 必须显示一个有效 `PoseStamped`；
- enable 必须返回 `success=True, message='pose tracking enabled'`。

任何一步失败都不得继续倾斜或行驶。特别是
`cannot enable pose tracking: no valid pose target has been received` 表示 capture
没有完成，tracker 仍然关闭。

只有 Servo 为 `code: 0`、指令约 40–60 Hz、机械臂没有跳动时才能继续。
如果出现 `code: 2`、奇异点、碰撞、明显振荡或红灯，立即执行第 11 节。

## 8. 当天首选：静态单侧倾斜（约 10–15 分钟）

这个测试不发送 Husky 底盘运动命令。它验证真实链路：

```text
D435i IMU -> roll/pitch -> stabilized_target_frame
-> one-shot PoseStamped -> MoveIt Servo -> Gen3
```

### 安全布置

- Home 可以用于测试，前提是 Home 动作正常完成、机械臂保持绿灯，并且启用后
  Servo 返回 `code: 0`。如果 Home 不适合当前场地，再使用 Kortex Web 选择
  关节弯曲、居中、远离自碰撞的姿态。
- 一人始终守着物理急停。
- 不要在机械臂运行时用手持续托举 Husky。
- 使用固定的 10–20 mm 低矮楔块、橡胶垫或刚性垫块；不要使用空心纸箱。
- 给其余轮子放置轮挡，避免车体滑动。
- 第一次只产生约 2–3 度倾斜，最多先不要超过 5 度。
- 在末端贴水平胶带或放置轻质空平板用于录像，不要放液体或重物。

### 操作

第 7 节已经在水平状态捕获目标并启用 tracker。确认 Servo 为 `code: 0` 后：

1. 水平保持并录像 5 秒。
2. 非常缓慢地让单侧车轮进入低矮楔块，不发送底盘速度命令。
3. 倾斜状态保持 5–10 秒。
4. 观察 Gen3 是否进行方向相反、连续而平滑的调整。
5. 缓慢恢复水平，再保持 5 秒。
6. 第一次完全稳定时，才考虑从另一侧重复一次。

另开终端持续观察状态：

```bash
ros2 topic echo /servo_node/status
```

静态倾斜测试通过应满足：

- 车体有清楚可见的 2–5 度 roll/pitch；
- Gen3 连续反向补偿，末端明显比车体水平；
- 恢复水平后，机械臂平滑回到初始状态；
- Servo 状态始终为 `code: 0`；
- 没有跳变、振荡、碰撞、红灯或楔块滑动；
- 视频、rosbag 和目标捕获记录均保存成功。

这个测试主要验证 roll/pitch 稳定。抬高一侧也会改变 `base_link` 原点高度；
当前默认不启用 IMU-only heave，因此末端可能随车体整体升高少量，不要求世界坐标
下的位置完全不动。

如果今天没有剩余使用时间，完成本节后直接执行第 11–12 节停止、分析和离场。

静态测试报告可使用：

```bash
ros2 run kinova_pose_goal hardware_stability_report \
  "$BAG" \
  --expected-travel 0.0 \
  --travel-tolerance 0.1 \
  --output "${BAG}_static_tilt_report.json"
```

## 9. 可选平地快速门槛：4 cm（约 10 秒）

```bash
ros2 run husky_hardware_tests straight_drive_test --ros-args \
  -p cmd_vel_topic:=/husky3/cmd_vel \
  -p message_type:=twist_stamped \
  -p speed:=0.02 \
  -p duration:=2.0
```

机械臂和底盘均平滑、Servo 仍为 `code: 0` 后直接进入障碍测试，不增加其他
前置运动。

## 10. 可选快速障碍演示：0.4–0.6 m

先确认车辆正对障碍、急停人员就位、录像已开始。以 0.02 m/s 行驶 25 秒：

```bash
ros2 run husky_hardware_tests straight_drive_test --ros-args \
  -p cmd_vel_topic:=/husky3/cmd_vel \
  -p message_type:=twist_stamped \
  -p speed:=0.02 \
  -p duration:=25.0
```

快速演示成功应当看到：

- Husky 在障碍处产生清楚可见的 roll/pitch；
- Gen3 做方向相反、连续而平滑的调整；
- 末端明显比车体平稳；
- 没有抖动、突然跳变、红灯、碰撞或奇异点停止；
- `/servo_node/status` 始终为 `code: 0`。

如果仍有安全时间，把路线延长到约 1 m，并执行正式命令：

```bash
ros2 run husky_hardware_tests straight_drive_test --ros-args \
  -p cmd_vel_topic:=/husky3/cmd_vel \
  -p message_type:=twist_stamped \
  -p speed:=0.02 \
  -p duration:=50.0
```

## 11. 立即停止顺序

异常时优先按物理急停。正常结束时：

1. 在底盘运动终端按 Ctrl-C；节点会重复发布零速度。
2. 禁用 tracker。
3. 暂停 Servo。
4. 停止 rosbag。

```bash
ros2 service call /kinova_pose_tracker/set_enabled \
  std_srvs/srv/SetBool '{data: false}'

ros2 service call /servo_node/pause_servo \
  std_srvs/srv/SetBool '{data: true}'

timeout 1 ros2 topic pub -r 20 /husky3/cmd_vel \
  geometry_msgs/msg/TwistStamped \
  "{header: {frame_id: 'base_link'}, twist: {linear: {x: 0.0}, angular: {z: 0.0}}}"
```

## 12. 快速结果判断和离场

停止录包后：

```bash
ros2 run kinova_pose_goal hardware_stability_report \
  "$BAG" \
  --expected-travel 0.5 \
  --travel-tolerance 0.2 \
  --output "${BAG}_report.json"
```

快速演示达到以下条件即可保留视频和 bag，之后再做完整分析：

- 约 0.3–0.7 m 行驶距离；
- 只捕获一个 `/kinova/target_pose`；
- 指令 40–60 Hz，Servo 状态只有 `0`；
- 末端跟踪 RMS 不超过 20 mm 和 5 度；
- 末端倾斜明显小于底盘倾斜。

退出容器后，在 Husky3 host 执行：

```bash
docker stop kinova-hwtest
docker ps
sudo ss -ntp | grep 192.168.1.10 || echo NONE
ip -4 addr show br0
```

预期没有测试容器、没有 Gen3 TCP 连接，并且 `br0` 仍保留持久地址
`192.168.1.100/24`。

## 13. 2026-07-29 现场故障记录

第一次静态抬车没有产生机械臂运动，原因已经由实时 graph 和日志确认：

- D435i 枚举为 USB 2.1/480M；raw/fused IMU 只有约 16 Hz，并周期性出现约
  1 s 间断；
- `imu_target_frame` 因此持续报告 0.25–0.35 s stale；
- `stabilized_target_frame` 确实响应到了约 2.5 度 roll，说明计算方向有效；
- capture 没有成功执行，`/kinova/target_pose` 没有消息；
- enable 被节点安全拒绝，日志为
  `cannot enable pose tracking: no valid pose target has been received`；
- tracker 和 controller 都没有输出，因此 Gen3 不动是正确的安全行为；
- 诊断 bag 已正常关闭，约 244 MB，只能证明 IMU/TF 响应，不能作为机械臂
  补偿通过证据。

下一次只在 USB 3、IMU 连续、capture/target/enable 三个门槛全部通过后进行倾斜。
