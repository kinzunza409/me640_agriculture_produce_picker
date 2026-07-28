#!/usr/bin/env bash
set -eo pipefail

# Usage: husky_teleop.sh [namespace] [frame_id]
#   namespace: husky3 (default, the real robot). Pass a200_0000 for the
#              Clearpath Gazebo sim. A leading '/' is added if omitted -- ROS 2
#              rejects a relative __ns remap.
#   frame_id:  stamped-message frame. Defaults to <namespace>/base_link, since
#              the Clearpath stack prefixes frame ids with the robot namespace
#              on real hardware; the sim publishes unprefixed frames, so
#              a200_0000 defaults to a bare base_link instead.
NAMESPACE="${1:-husky3}"
NAMESPACE="/${NAMESPACE#/}"

case "$NAMESPACE" in
  /a200_0000) DEFAULT_FRAME_ID="base_link" ;;
  *) DEFAULT_FRAME_ID="${NAMESPACE#/}/base_link" ;;
esac
FRAME_ID="${2:-$DEFAULT_FRAME_ID}"

# Starting linear speed in m/s. teleop_twist_keyboard's own default is 0.5,
# which is brisk for a Husky indoors; q/z still adjust it live at runtime.
SPEED="${TELEOP_SPEED:-0.25}"

source /opt/ros/jazzy/setup.bash

# From Jazzy on, the Clearpath stack expects geometry_msgs/msg/TwistStamped on
# <namespace>/cmd_vel (twist_mux then forwards to platform/cmd_vel), so
# teleop_twist_keyboard must be told to stamp its messages -- it publishes plain
# Twist by default.
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -r "__ns:=${NAMESPACE}" \
  -p stamped:=true \
  -p frame_id:="${FRAME_ID}" \
  -p speed:="${SPEED}"
