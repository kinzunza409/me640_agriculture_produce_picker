#!/usr/bin/env bash
set -euo pipefail

# Build and start the linux-gpu dev container on the laptop, then drop into a
# fish shell inside it. This is the CLI equivalent of "Reopen in Container" for
# .devcontainer/linux-gpu/devcontainer.json, plus the ROS 2 networking flags
# needed to see the Husky's graph over the shared wifi.
#
# Usage:
#   ./scripts/startup_fish.sh              # build (if needed) + start + enter
#   ./scripts/startup_fish.sh --no-build   # reuse the existing image
#   ./scripts/startup_fish.sh --rebuild    # force a rebuild (no cache reuse skip)
#   ./scripts/startup_fish.sh --no-gpu     # skip the NVIDIA CDI device
#   ./scripts/startup_fish.sh --shell bash # enter bash instead of fish
#
# Env overrides: CONTAINER_ENGINE, GPU_IMAGE, GPU_CONTAINER, ROS_DOMAIN_ID,
#                RMW_IMPLEMENTATION, HUSKY_DISCOVERY_SERVER

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

IMAGE="${GPU_IMAGE:-me640-jazzy-gpu:laptop}"
CONTAINER="${GPU_CONTAINER:-me640-gpu-dev}"
BUILD_LOG="/tmp/linux_gpu_container_build.log"

DO_BUILD=1
FORCE_BUILD=0
USE_GPU=1
SHELL_CMD="fish"

while [ $# -gt 0 ]; do
  case "$1" in
    --no-build) DO_BUILD=0 ;;
    --rebuild)  FORCE_BUILD=1 ;;
    --no-gpu)   USE_GPU=0 ;;
    --shell)    SHELL_CMD="${2:?--shell needs an argument}"; shift ;;
    -h|--help)  sed -n '3,16p' "${BASH_SOURCE[0]}"; exit 0 ;;
    *) echo "Unknown option: $1" >&2; exit 1 ;;
  esac
  shift
done

# ---------------------------------------------------------------------------
# Container engine
#
# The linux-gpu variant is a rootless Podman setup on this laptop (see
# CLAUDE.md); Podman also emulates the Docker CLI, so the flags below are the
# same either way. Prefer podman, fall back to docker.
# ---------------------------------------------------------------------------
if [ -n "${CONTAINER_ENGINE:-}" ]; then
  ENGINE="$CONTAINER_ENGINE"
elif command -v podman >/dev/null 2>&1; then
  ENGINE="podman"
elif command -v docker >/dev/null 2>&1; then
  ENGINE="docker"
else
  echo "Neither podman nor docker found on PATH." >&2
  exit 1
fi
echo "Using container engine: ${ENGINE}"

# ---------------------------------------------------------------------------
# Build
#
# Unlike jazzy-minimal, .devcontainer/Dockerfile has real COPY steps
# (build_clearpath_configs.sh and ros_ws/config/clearpath), so the build needs
# the repo root as its context -- it can't be fed on stdin the way
# husky_deploy.sh does it.
# ---------------------------------------------------------------------------
if [ "$DO_BUILD" = "1" ]; then
  if [ "$FORCE_BUILD" = "0" ] && "$ENGINE" image inspect "$IMAGE" >/dev/null 2>&1; then
    echo "Image ${IMAGE} already exists; skipping build (use --rebuild to force)."
  else
    echo "Building ${IMAGE} from .devcontainer/Dockerfile..."
    echo "Build log: ${BUILD_LOG}"
    echo "Watch it with:  alias watchlog 'tail -f ${BUILD_LOG}'"
    if ! "$ENGINE" build \
        --network=host \
        -f "$REPO_ROOT/.devcontainer/Dockerfile" \
        -t "$IMAGE" \
        "$REPO_ROOT" >"$BUILD_LOG" 2>&1; then
      echo "Build failed. Last 40 lines of ${BUILD_LOG}:" >&2
      tail -n 40 "$BUILD_LOG" >&2
      exit 1
    fi
    echo "Build finished."
  fi
fi

# ---------------------------------------------------------------------------
# GUI / GPU passthrough (mirrors linux-gpu/devcontainer.json runArgs)
# ---------------------------------------------------------------------------
# devcontainer.json does this in initializeCommand; rviz/gz need it for X.
xhost +local: >/dev/null 2>&1 || true

RUN_ARGS=(
  --security-opt label=disable
  --device /dev/dri                    # iGPU render node -- rviz draws here
  -v /tmp/.X11-unix:/tmp/.X11-unix
  -v /dev:/dev                         # RealSense: /dev/video*+/dev/media*, node numbers aren't stable
)

# --userns=keep-id is Podman-only, and is what keeps files written to the
# bind-mounted repo owned by the host user. Docker containers already run as
# real root and don't take this form of the flag.
if [ "$ENGINE" != "docker" ]; then
  RUN_ARGS+=(--userns=keep-id:uid=0,gid=0)
fi

if [ -n "${XDG_RUNTIME_DIR:-}" ]; then
  RUN_ARGS+=(-v "${XDG_RUNTIME_DIR}:${XDG_RUNTIME_DIR}")
fi

# NVIDIA via CDI (nvidia.com/gpu=all). If no CDI spec is installed the run
# would fail outright, so degrade to iGPU-only rendering with a warning.
if [ "$USE_GPU" = "1" ]; then
  if ls /etc/cdi/*.json /etc/cdi/*.yaml /var/run/cdi/*.json /var/run/cdi/*.yaml >/dev/null 2>&1; then
    RUN_ARGS+=(--device nvidia.com/gpu=all)   # 3060 for CUDA / compute
  else
    echo "WARNING: no CDI spec found under /etc/cdi or /var/run/cdi -- starting without the NVIDIA GPU."
    echo "         Generate one with: sudo nvidia-ctk cdi generate --output=/etc/cdi/nvidia.yaml"
  fi
fi

# ---------------------------------------------------------------------------
# ROS 2 networking -- seeing the Husky
#
# Assumption: the laptop and the Husky are on the same wifi/subnet and share a
# ROS_DOMAIN_ID, so ordinary Fast DDS simple discovery finds the robot. That
# needs host networking (the default rootless/bridge netns has no route for DDS
# multicast, and its NAT breaks the unicast locators peers advertise) and host
# IPC (so the shared-memory transport doesn't hit lock errors).
#
# FASTDDS_BUILTIN_TRANSPORTS=UDPv4 forces UDP and skips shared memory entirely
# -- the same setting the Husky-side container uses.
#
# If the Husky's graph turns out to sit behind a Fast DDS discovery server
# instead of plain multicast, set HUSKY_DISCOVERY_SERVER=<robot-ip>:11811 and
# this script will add the discovery-server + super-client vars too.
# ---------------------------------------------------------------------------
ENV_ARGS=(
  -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}"
  -e "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
  -e ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
  -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4
  -e "DISPLAY=${DISPLAY:-:0}"
  -e QT_QPA_PLATFORM=xcb                 # OGRE is GLX/X11 -- force X, not Wayland
)

if [ -n "${XDG_RUNTIME_DIR:-}" ]; then
  ENV_ARGS+=(-e "XDG_RUNTIME_DIR=${XDG_RUNTIME_DIR}")
fi

if [ -n "${HUSKY_DISCOVERY_SERVER:-}" ]; then
  echo "Using Fast DDS discovery server at ${HUSKY_DISCOVERY_SERVER}"
  ENV_ARGS+=(
    -e "ROS_DISCOVERY_SERVER=${HUSKY_DISCOVERY_SERVER};"
    -e ROS_SUPER_CLIENT=True
  )
fi

# ---------------------------------------------------------------------------
# Run
#
# Repo mounted at /project exactly like husky_deploy.sh and the devcontainers,
# so /root/.bashrc's `source /project/ros_ws/install/setup.bash` lines up.
# ---------------------------------------------------------------------------
"$ENGINE" rm -f "$CONTAINER" >/dev/null 2>&1 || true

echo "Starting ${CONTAINER}..."
"$ENGINE" run -d \
  --name "$CONTAINER" \
  --hostname=ros \
  --network=host \
  --ipc=host \
  "${RUN_ARGS[@]}" \
  "${ENV_ARGS[@]}" \
  -v "$REPO_ROOT":/project \
  -w /project \
  "$IMAGE" \
  tail -f /dev/null

echo "Entering ${CONTAINER} (${SHELL_CMD})..."
echo "Check the Husky is visible with:  ros2 node list  /  ros2 topic list"
exec "$ENGINE" exec -it "$CONTAINER" "$SHELL_CMD"
