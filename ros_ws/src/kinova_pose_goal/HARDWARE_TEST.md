# Husky3 + Gen3 `target_frame` 实机验收卡

> 这是本项目唯一的现场操作卡。命令以 ROS 2 Jazzy、Husky3 onboard PC、
> `jazzy-minimal` 容器和真实 Gen3 为准。

## 1. 本轮目标

Kyle 的 `d435i_localization` 发布 `odom -> target_frame` 和融合后的
`odom -> base_link`。本节点只做下面一件事：

1. 启动时捕获一次 `target_frame -> end_effector_link`；
2. 之后始终使用最新 TF；
3. Husky 被轻微 roll/pitch 扰动时，Gen3 调整关节，使
   `target_frame -> end_effector_link` 尽量不变。

本轮不使用 `fake_target_frame`、`stabilized_target_frame` 或
`imu_target_frame_node`，不测试 IMU-only Z，也不先做 1 m 行驶。纯竖直抬升目前
不是验收项，因为现有融合没有可靠观测绝对高度。

## 2. 安全和停止条件

- 一人始终守在 Husky/Gen3 急停旁；机械臂周围完全清空。
- Gen3 必须绿灯；只能有一个 Kortex 客户端和一个 RealSense 相机进程。
- 不把液体、重物或锋利物固定在末端。
- 第一次只让一侧轮迹低速通过固定低垫，目标车体倾角约 2–3°；不手抬车、
  不同时垫高多侧。
- 出现红灯、碰撞、振荡、突然跳动、TF/IMU 丢失、Servo 非 0 状态时立即急停。
- 卡中所有运动步骤均需现场操作者明确同意后执行。

正常停止命令见第 9 节。物理危险时急停优先，不要为了保存 rosbag 延迟急停。

## 3. Husky host：一分钟检查

在 SSH 登录后的 Husky3 host 执行，不要在 Docker 中执行：

```bash
cd /home/robot/projects/me640_kinova_hwtest_20260728

echo BRANCH
git branch --show-current
git log -1 --oneline

echo NETWORK
ip route get 192.168.1.10
timeout 3 bash -c '</dev/tcp/192.168.1.10/10000' \
  && echo KORTEX_PORT_REACHABLE \
  || echo KORTEX_PORT_UNREACHABLE

echo DEVICES
lsusb | grep -E '8086:0b3a|RealSense' || echo D435I_NOT_FOUND
lsusb -t

echo OWNERS
sudo ss -ntp | grep 192.168.1.10 || echo NO_EXISTING_KINOVA_CONNECTION
ps -eo pid,args | grep -E \
  '[r]ealsense2_camera|[i]mu_filter_madgwick|[e]kf_node|[r]os2_control_node|[m]ove_group'
```

只在以下条件都满足时继续：

- 分支/提交是已经整合最新 `origin/main` 与 `kinova_pose_goal` 的测试版本；
- Gen3 路由为 `dev br0 src 192.168.1.100`，端口 reachable；
- D435i 显示在 USB 3 总线上（`5000M` 或更高，不是 `480M`）；
- 没有别人正在连接 Gen3 或占用 D435i。

`192.168.1.100/24` 是 Husky3 连接 Gen3 的持久地址，不要删除。

## 4. 进入 `jazzy-minimal` 并构建一次

如果镜像或 Dockerfile 没有变化，不需要重复构建镜像。进入已有容器：

```bash
docker start kinova-hwtest 2>/dev/null || true
docker exec -it kinova-hwtest bash
```

如果容器不存在，才在 Husky host 的测试仓库执行：

```bash
HUSKY_JAZZY_IMAGE=me640-jazzy-minimal:kinova-hwtest \
HUSKY_JAZZY_CONTAINER=kinova-hwtest \
./scripts/husky_deploy.sh
```

在容器中只构建本轮所需包：

```bash
cd /project/ros_ws
source /opt/ros/jazzy/setup.bash
source /opt/kinova_kortex/setup.bash
source /opt/realsense_ws/install/setup.bash

colcon --log-base log_target_hw build \
  --build-base build_target_hw \
  --install-base install_target_hw \
  --packages-select d435i_localization kinova_pose_goal

source install_target_hw/setup.bash
```

后面每个容器终端都先执行：

```bash
source /opt/ros/jazzy/setup.bash
source /opt/kinova_kortex/setup.bash
source /opt/realsense_ws/install/setup.bash
source /project/ros_ws/install_target_hw/setup.bash
```

## 5. 启动三个长期进程

### 终端 1：真实 Gen3 driver、ros2_control 和 MoveIt

```bash
ros2 launch \
  kinova_gen3_7dof_robotiq_2f_85_moveit_config \
  robot.launch.py \
  robot_ip:=192.168.1.10 \
  use_fake_hardware:=false \
  use_internal_bus_gripper_comm:=true \
  launch_rviz:=false
```

出现 Kortex、controller、MoveIt error 时停止，不进入运动测试。

### 终端 2：Kyle 的 D435i、Madgwick、EKF 和 `target_frame`

Husky 保持静止且近似水平。第一次联调不重置共享 platform odom：

```bash
ros2 launch d435i_localization bringup.launch.py \
  reset_platform_odom:=false
```

这里必须由 Kyle 的包发布 `target_frame`。不要同时启动
`imu_target_frame.launch.py`、`fake_target_tracking.launch.py` 或第二个 RealSense。

### 终端 3：MoveIt Servo 和 tracker（默认关闭）

```bash
ros2 launch kinova_pose_goal servo_tracking.launch.py \
  robot_ip:=192.168.1.10 \
  use_fake_hardware:=false \
  use_internal_bus_gripper_comm:=true \
  require_recording_marker:=true
```

此时机械臂不应主动运动。

## 6. 终端 4：数据门槛、录包、捕获和启用

先执行数据门槛：

```bash
echo BASIC_DATA
timeout 5 ros2 topic echo /joint_states --once >/dev/null && echo JOINTS_OK
timeout 5 ros2 topic echo /imu/data --once >/dev/null && echo IMU_OK

echo TF_CHAIN
timeout 6 ros2 run tf2_ros tf2_echo odom target_frame
timeout 6 ros2 run tf2_ros tf2_echo target_frame base_link
timeout 6 ros2 run tf2_ros tf2_echo target_frame end_effector_link

echo SINGLE_OWNERS
ps -eo args | grep '[r]ealsense2_camera_node' | wc -l
ps -eo args | grep '[e]kf_node' | wc -l

echo TRACKER_SILENT
timeout 3 ros2 topic echo /servo_node/pose_target_cmds --once >/dev/null \
  && echo UNEXPECTED_ARM_COMMAND \
  || echo TRACKER_SILENT_OK
```

要求：`JOINTS_OK`、`IMU_OK`、三个 TF 均连续可用、相机和本轮 EKF 各一个，且输出
`TRACKER_SILENT_OK`。TF 最初等待约 1–2 秒可以接受；持续缺 frame 不可继续。

启动 90 秒限时录包并等待 ready marker：

```bash
LOG=/tmp/kinova_bag_$(date +%Y%m%d_%H%M%S).log
ros2 run kinova_pose_goal record_hardware_stability_bag 90 >"$LOG" 2>&1 &
RECORDER_HELPER_PID=$!

for i in $(seq 1 100); do
  test -f /tmp/kinova_rosbag_ready && break
  sleep 0.1
done

test -f /tmp/kinova_rosbag_ready \
  && echo BAG_RECORDING_READY \
  || { echo BAG_NOT_READY; cat "$LOG"; false; }
cat /tmp/kinova_active_bag_path
```

然后让 Servo 接受绝对 Pose 指令：

```bash
ros2 service call /servo_node/switch_command_type \
  moveit_msgs/srv/ServoCommandType '{command_type: 2}'
```

下面的命令读取一次最新 `target_frame -> end_effector_link`，并且只发布一个
`PoseStamped` 到 `/kinova/target_pose`：

```bash
python3 - <<'PY'
import time
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

rclpy.init()
node = rclpy.create_node('capture_target_pose_once')
buffer = Buffer()
listener = TransformListener(buffer, node)

transform = None
deadline = time.monotonic() + 8.0
while rclpy.ok() and time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=0.1)
    try:
        transform = buffer.lookup_transform(
            'target_frame', 'end_effector_link', Time(),
            timeout=Duration(seconds=0.1))
        break
    except Exception:
        pass

if transform is None:
    node.destroy_node()
    rclpy.shutdown()
    raise RuntimeError('target_frame -> end_effector_link is unavailable')

qos = QoSProfile(depth=1)
qos.reliability = ReliabilityPolicy.RELIABLE
qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
publisher = node.create_publisher(PoseStamped, '/kinova/target_pose', qos)

deadline = time.monotonic() + 5.0
while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=0.1)
if publisher.get_subscription_count() == 0:
    node.destroy_node()
    rclpy.shutdown()
    raise RuntimeError('kinova_pose_tracker is not subscribed')

message = PoseStamped()
message.header.stamp = node.get_clock().now().to_msg()
message.header.frame_id = 'target_frame'
message.pose.position.x = transform.transform.translation.x
message.pose.position.y = transform.transform.translation.y
message.pose.position.z = transform.transform.translation.z
message.pose.orientation = transform.transform.rotation
publisher.publish(message)
rclpy.spin_once(node, timeout_sec=0.5)
print('TARGET_CAPTURED_ONCE', message)
node.destroy_node()
rclpy.shutdown()
PY
```

保持 Husky 和 Gen3 静止，最后显式启用稳定：

```bash
ros2 service call /kinova_pose_tracker/set_enabled \
  std_srvs/srv/SetBool '{data: true}'

sleep 2
timeout 5 ros2 topic echo /servo_node/status --once
timeout 5 ros2 topic hz /servo_node/pose_target_cmds
```

只有 enable 返回 `success=True, message='pose tracking enabled'`、机械臂没有初始
跳变、Servo 为 `code: 0`、指令约 40–60 Hz 时，才允许进行第 7 节。

## 7. 实测动作：一侧轮子低速驶过低垫

保持 tracker 已启用、录包正在运行：

1. 将厚度约 10–20 mm、不会压塌或滑动的低垫固定在一侧轮迹中；
2. 让对应轮胎距低垫很近，清出至少 0.5 m 前方空间；
3. 静止 5 秒作为基线；
4. 现场人员确认可以移动后，由操作者使用 Husky 现有手动控制低速直行；
5. 一侧轮胎爬上、经过并离开低垫；获得完整扰动过程后由操作者停车；
6. 恢复水平后静止 5 秒，然后立即按第 8 节停止。

本卡不预设前进距离，也不另外发布自动 `cmd_vel`。操作者根据垫子位置和现场空间
决定何时停车。距离仍受 Gen3 实际工作空间约束：若机械臂明显接近最大伸展、关节
限制，或者 Servo 出现非 0 状态，应立即停车并执行第 8 节，不能靠继续前进验证。

现场应看到 Gen3 连续、平滑地反向调整，末端相对房间/`target_frame` 的姿态变化
明显小于 Husky 车体变化；同时，末端不应简单跟随底盘向前平移。不要仅凭关节
是否移动判断成功。

如果这个单垫门槛通过，下一轮才考虑更长的 rough-terrain 路线；不要在同一个 bag
中追加第二种路线。

## 8. 正常停止并完成 rosbag

在终端 4 执行：

```bash
ros2 service call /kinova_pose_tracker/set_enabled \
  std_srvs/srv/SetBool '{data: false}'

ros2 service call /servo_node/pause_servo \
  std_srvs/srv/SetBool '{data: true}'

if kill -0 "$RECORDER_HELPER_PID" 2>/dev/null; then
  kill -INT "$RECORDER_HELPER_PID"
  wait "$RECORDER_HELPER_PID"
fi

cat "$LOG"
BAG=$(cat /tmp/kinova_last_complete_bag_path)
echo "BAG=$BAG"
ros2 bag info "$BAG"
```

必须看到 `BAG_COMPLETE` 且 `ros2 bag info` 可读，才算留下有效证据。随后依次在
终端 3、终端 2、终端 1 按一次 Ctrl-C，等待各进程正常退出。

## 9. 验收标准

本轮通过需要同时满足：

- `/kinova/target_pose` 只有 1 条；
- `/servo_node/pose_target_cmds` 为 40–60 Hz；
- Servo status 全程只有 code 0；
- 无初始跳变、振荡、红灯、碰撞、奇异点或 joint-bound stop；
- `target_frame -> end_effector_link` 的位置误差 RMS 不超过 20 mm；
- `target_frame -> end_effector_link` 的姿态误差 RMS 不超过 5°；
- 末端 roll/pitch 变化不超过车体 roll/pitch 变化的 50%。

未达到全部条件时保留 bag 并记录为未通过，不在现场放宽安全阈值。

## 10. 离场检查

退出到 Husky host。确认无人继续使用本测试容器后执行：

```bash
docker stop kinova-hwtest

echo RUNNING_CONTAINERS
docker ps

echo KINOVA_CONNECTIONS
sudo ss -ntp | grep 192.168.1.10 || echo NONE

echo GEN3_NETWORK
ip route get 192.168.1.10
ip -4 addr show br0
```

预期没有本测试容器、没有 Gen3 TCP 连接；`br0` 仍保留
`192.168.1.100/24`，不要删除该地址。

## 11. 文档边界

- 历史现场结果保存在 `FIELD_RESULT_2026-07-29.md`，不混入操作卡。
- 仿真量化结果保存在桌面 `reports/stability_formal_v2/`，不能替代真实硬件验收。
- 未来的一键 launch、低延迟优化和 rough-terrain 行驶属于后续工作，不在本轮
  现场命令中边改边试。
