#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

IMAGE="${HUSKY_JAZZY_IMAGE:-me640-jazzy-minimal:husky3}"
CONTAINER="${HUSKY_JAZZY_CONTAINER:-husky-jazzy-deploy}"
SERIAL_DEVICE="${HUSKY_SERIAL_DEVICE:-/dev/clearpath/prolific}"
CAMERA_DEVICE="${HUSKY_CAMERA_DEVICE:-}"

# --network=host for the BUILD (not just the run below). On husky2 the build
# sandbox could not resolve any hostname -- every apt-get update and git clone
# in the Dockerfile died with "Temporary failure resolving" -- while the host
# itself and plain `docker run` containers resolved fine. The Husky's
# /etc/resolv.conf lists only the systemd-resolved stub at 127.0.0.53, which
# Docker will not pass into a sandbox; it substitutes public resolvers, and
# something about the build namespace (vs. the runtime bridge) cannot reach
# them here. Building in the host netns sidesteps it: the stub resolver works
# exactly as it does on the host.
echo "Building ${IMAGE} from .devcontainer/jazzy-minimal/Dockerfile..."
docker build \
  --network=host \
  -f "$REPO_ROOT/.devcontainer/jazzy-minimal/Dockerfile" \
  -t "$IMAGE" \
  "$REPO_ROOT"

DEVICE_ARGS=(--device="$SERIAL_DEVICE")
if [ -n "$CAMERA_DEVICE" ]; then
  DEVICE_ARGS+=(--device="$CAMERA_DEVICE")
fi

docker rm -f "$CONTAINER" >/dev/null 2>&1 || true

echo "Starting ${CONTAINER}..."
docker run -d \
  --name "$CONTAINER" \
  --hostname=ros-jazzy \
  --network=host \
  --ipc=host \
  "${DEVICE_ARGS[@]}" \
  -e ROS_DOMAIN_ID=0 \
  -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  -e ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET \
  -e 'ROS_DISCOVERY_SERVER=127.0.0.1:11811;' \
  -e ROS_SUPER_CLIENT=True \
  -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
  -v "$REPO_ROOT":/project \
  -w /project \
  "$IMAGE" \
  tail -f /dev/null

echo "Entering ${CONTAINER}..."
exec docker exec -it "$CONTAINER" bash
