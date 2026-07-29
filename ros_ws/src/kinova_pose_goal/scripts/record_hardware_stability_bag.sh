#!/usr/bin/env bash

set -Eeuo pipefail

duration_seconds="${1:-90}"
bag_path="${2:-/project/ros_ws/bags/tilt_confirmation_$(date +%Y%m%d_%H%M%S)}"
active_path_file=/tmp/kinova_active_bag_path
ready_file=/tmp/kinova_rosbag_ready
complete_path_file=/tmp/kinova_last_complete_bag_path

if ! [[ "$duration_seconds" =~ ^[1-9][0-9]*$ ]]; then
  echo "ERROR: duration must be a positive integer number of seconds" >&2
  exit 2
fi

if ! command -v ros2 >/dev/null 2>&1; then
  echo "ERROR: ros2 is not available; source the Jazzy and workspace setup files" >&2
  exit 2
fi

if pgrep -af '[r]os2 bag record' >/dev/null 2>&1; then
  echo "ERROR: another ros2 bag recorder is already running" >&2
  pgrep -af '[r]os2 bag record' >&2 || true
  exit 2
fi

mkdir -p "$(dirname "$bag_path")"
rm -f "$active_path_file" "$ready_file"
printf '%s\n' "$bag_path" > "$active_path_file"

recorder_pid=''
forward_stop() {
  if [[ -n "$recorder_pid" ]] && kill -0 "$recorder_pid" 2>/dev/null; then
    echo
    echo "Stopping rosbag cleanly; wait for BAG_COMPLETE..."
    kill -INT "$recorder_pid" 2>/dev/null || true
  fi
}
trap forward_stop INT TERM

timeout --signal=INT --kill-after=10s "${duration_seconds}s" \
  ros2 bag record -o "$bag_path" \
    /camera/camera/imu \
    /imu/data \
    /joint_states \
    /tf \
    /tf_static \
    /kinova/target_pose \
    /kinova/measured_chassis_tilt \
    /kinova/target_frame_compensation \
    /servo_node/pose_target_cmds \
    /servo_node/status \
    /husky3/platform/odom &
recorder_pid=$!

recording_ready=false
for _ in $(seq 1 100); do
  if ! kill -0 "$recorder_pid" 2>/dev/null; then
    break
  fi
  if find "$bag_path" -maxdepth 1 -type f -name '*.mcap' -size +0c \
      -print -quit 2>/dev/null | grep -q .; then
    recording_ready=true
    break
  fi
  sleep 0.1
done

if [[ "$recording_ready" != true ]]; then
  echo "ERROR: rosbag did not create a non-empty MCAP file" >&2
  forward_stop
  wait "$recorder_pid" 2>/dev/null || true
  rm -f "$active_path_file" "$ready_file"
  exit 1
fi

touch "$ready_file"
echo "BAG_RECORDING_READY"
echo "BAG=$bag_path"
echo "Perform capture/enable and one tilt trial now."
echo "When level again, disable tracking and pause Servo, then press Ctrl-C here once."

set +e
wait "$recorder_pid"
recorder_status=$?
set -e
trap - INT TERM

rm -f "$ready_file"

if [[ ! -s "$bag_path/metadata.yaml" ]]; then
  echo "ERROR: rosbag stopped without a complete metadata.yaml (status $recorder_status)" >&2
  rm -f "$active_path_file"
  exit 1
fi

if ! ros2 bag info "$bag_path" >/dev/null; then
  echo "ERROR: ros2 bag info could not read the completed bag" >&2
  rm -f "$active_path_file"
  exit 1
fi

printf '%s\n' "$bag_path" > "$complete_path_file"
rm -f "$active_path_file"
echo "BAG_COMPLETE"
echo "BAG=$bag_path"
ros2 bag info "$bag_path"
