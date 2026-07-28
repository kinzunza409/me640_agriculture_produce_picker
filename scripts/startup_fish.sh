#!/usr/bin/env bash
set -euo pipefail

# Build and start the linux-gpu dev container on the laptop, then drop into a
# fish shell inside it. This is the CLI equivalent of "Reopen in Container" for
# .devcontainer/linux-gpu/devcontainer.json, plus the ROS 2 networking flags
# needed to see the Husky's graph over the shared wifi.
#
# Re-running it just execs back into the container if one is already there, so
# it doubles as "attach"; --recreate tears it down and starts clean.
#
# Usage:
#   ./scripts/startup_fish.sh              # build/start if needed, else attach
#   ./scripts/startup_fish.sh --recreate   # tear down and start a fresh container
#   ./scripts/startup_fish.sh --no-build   # reuse the existing image
#   ./scripts/startup_fish.sh --rebuild    # force a rebuild (no cache reuse skip)
#   ./scripts/startup_fish.sh --no-gpu     # skip the NVIDIA CDI device
#   ./scripts/startup_fish.sh --shell bash # enter bash instead of fish
#   ./scripts/startup_fish.sh --no-discovery-server   # plain multicast discovery
#
# Env overrides: CONTAINER_ENGINE, GPU_IMAGE, GPU_CONTAINER, ROS_DOMAIN_ID,
#                RMW_IMPLEMENTATION, HUSKY_HOST, HUSKY_DISCOVERY_SERVER

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

IMAGE="${GPU_IMAGE:-me640-jazzy-gpu:laptop}"
CONTAINER="${GPU_CONTAINER:-me640-gpu-dev}"
BUILD_LOG="/tmp/linux_gpu_container_build.log"

HUSKY_HOST="${HUSKY_HOST:-husky3.local}"
DISCOVERY_PORT="${HUSKY_DISCOVERY_PORT:-11811}"

DO_BUILD=1
FORCE_BUILD=0
FORCE_RECREATE=0
USE_GPU=1
USE_DISCOVERY_SERVER=1
SHELL_CMD="fish"

while [ $# -gt 0 ]; do
  case "$1" in
    --no-build) DO_BUILD=0 ;;
    --rebuild)  FORCE_BUILD=1 ;;
    --no-gpu)   USE_GPU=0 ;;
    --no-discovery-server) USE_DISCOVERY_SERVER=0 ;;
    --recreate) FORCE_RECREATE=1 ;;
    --shell)    SHELL_CMD="${2:?--shell needs an argument}"; shift ;;
    -h|--help)  sed -n '4,22p' "${BASH_SOURCE[0]}"; exit 0 ;;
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
# Reuse an existing container
#
# Re-running this script should drop you back into the container you already
# have -- recreating it would kill whatever is running inside (nodes, bags,
# builds) and throw away the colcon state under /project's build dirs. Only
# --recreate tears it down; that's also what you want after changing the
# discovery address, GPU flags, or anything else baked in at `run` time.
# ---------------------------------------------------------------------------
CONTAINER_STATE="$("$ENGINE" inspect -f '{{.State.Status}}' "$CONTAINER" 2>/dev/null || true)"
ATTACH_EXISTING=0
if [ -n "$CONTAINER_STATE" ] && [ "$FORCE_RECREATE" = "0" ]; then
  ATTACH_EXISTING=1
  DO_BUILD=0
  echo "Container ${CONTAINER} already exists (${CONTAINER_STATE}); reusing it (use --recreate to rebuild it)."
fi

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
# Worth redoing even when reusing a container -- the host's X ACL resets on
# logout, and a container that outlives that would lose GUI access.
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
if [ "$USE_GPU" = "1" ] && [ "$ATTACH_EXISTING" = "0" ]; then
  # compgen so one missing pattern (e.g. no *.json alongside nvidia.yaml)
  # doesn't make the whole check fail.
  if compgen -G "/etc/cdi/*" >/dev/null || compgen -G "/var/run/cdi/*" >/dev/null; then
    RUN_ARGS+=(--device nvidia.com/gpu=all)   # 3060 for CUDA / compute
  else
    echo "WARNING: no CDI spec found under /etc/cdi or /var/run/cdi -- starting without the NVIDIA GPU."
    echo "         Generate one with: sudo nvidia-ctk cdi generate --output=/etc/cdi/nvidia.yaml"
  fi
fi

# ---------------------------------------------------------------------------
# ROS 2 networking -- seeing the Husky
#
# Host networking (the rootless/bridge netns has no route for DDS multicast and
# its NAT breaks the unicast locators peers advertise) plus host IPC (so the
# shared-memory transport doesn't hit lock errors).
# FASTDDS_BUILTIN_TRANSPORTS=UDPv4 forces UDP and skips shared memory entirely,
# matching the Husky-side jazzy-minimal container.
#
# Same wifi + same ROS_DOMAIN_ID is NOT enough on its own: the Husky's graph
# runs in Fast DDS discovery-server mode, so its participants never answer
# multicast SPDP. Verified against husky3 -- UDP 7400 (the domain-0 multicast
# metatraffic port) is closed there while 7410-7414 (unicast metatraffic) and
# 11811 (the discovery server) are bound. So the laptop has to join as a
# SUPER_CLIENT of that server; plain multicast and ROS_STATIC_PEERS both come
# back empty.
#
# HUSKY_HOST is resolved here on the host because the robot is advertised over
# mDNS (husky3.local) and the container has no avahi/nss-mdns. Override with
# HUSKY_DISCOVERY_SERVER=<ip>:11811 to skip resolution, or pass
# --no-discovery-server for plain multicast discovery.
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

if [ "$USE_DISCOVERY_SERVER" = "1" ]; then
  DISCOVERY_SERVER="${HUSKY_DISCOVERY_SERVER:-}"

  if [ -z "$DISCOVERY_SERVER" ]; then
    # Fast DDS wants an IP here, and .local names only resolve via mDNS on the
    # host -- so resolve now rather than handing the container a hostname.
    # `|| true` on both: a failed lookup must fall through to the warning
    # below, and under `set -e` a non-zero command substitution in an
    # assignment kills the script outright.
    HUSKY_IP="$(getent ahostsv4 "$HUSKY_HOST" 2>/dev/null | awk 'NR==1{print $1}' || true)"
    if [ -z "$HUSKY_IP" ] && command -v avahi-resolve >/dev/null 2>&1; then
      HUSKY_IP="$(avahi-resolve -4 -n "$HUSKY_HOST" 2>/dev/null | awk '{print $2}' || true)"
    fi
    if [ -n "$HUSKY_IP" ]; then
      DISCOVERY_SERVER="${HUSKY_IP}:${DISCOVERY_PORT}"
    else
      echo "WARNING: could not resolve ${HUSKY_HOST} -- starting without the discovery server."
      echo "         The Husky will NOT appear in 'ros2 node list'. Re-run with either:"
      echo "           HUSKY_HOST=<name> ./scripts/startup_fish.sh"
      echo "           HUSKY_DISCOVERY_SERVER=<robot-ip>:${DISCOVERY_PORT} ./scripts/startup_fish.sh"
    fi
  fi

  if [ -n "$DISCOVERY_SERVER" ]; then
    echo "Fast DDS discovery server: ${DISCOVERY_SERVER} (${HUSKY_HOST})"
    ENV_ARGS+=(
      -e "ROS_DISCOVERY_SERVER=${DISCOVERY_SERVER};"
      -e ROS_SUPER_CLIENT=True
    )
  fi
fi

# ---------------------------------------------------------------------------
# Run
#
# Repo mounted at /project exactly like husky_deploy.sh and the devcontainers,
# so /root/.bashrc's `source /project/ros_ws/install/setup.bash` lines up.
# ---------------------------------------------------------------------------
if [ "$ATTACH_EXISTING" = "1" ]; then
  if [ "$CONTAINER_STATE" != "running" ]; then
    echo "Starting stopped container ${CONTAINER}..."
    "$ENGINE" start "$CONTAINER" >/dev/null
  fi

  # Env is fixed at `run` time, so a container created against the Husky's old
  # address keeps pointing there even after DHCP moves the robot. Compare and
  # say so rather than letting discovery silently come back empty.
  RUNNING_SERVER="$("$ENGINE" inspect -f \
    '{{range .Config.Env}}{{println .}}{{end}}' "$CONTAINER" 2>/dev/null \
    | sed -n 's/^ROS_DISCOVERY_SERVER=//p' | tr -d ';' || true)"
  WANTED_SERVER="${DISCOVERY_SERVER:-}"
  if [ "$RUNNING_SERVER" != "$WANTED_SERVER" ]; then
    echo "WARNING: running container points at discovery server '${RUNNING_SERVER:-<none>}',"
    echo "         but this invocation resolved '${WANTED_SERVER:-<none>}'."
    echo "         Re-run with --recreate to pick up the new address."
  fi
else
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
fi

# The image's /root/.bashrc sources the realsense and /project/ros_ws overlays,
# but the fish side only gets /opt/ros/jazzy from the ros2.fish plugin -- so a
# package built in the workspace is invisible from the shell this script drops
# you into ("Package 'd435i_localization' not found"). Drop in a conf.d snippet
# that mirrors what bash does. Written at startup rather than baked into the
# image so it needs no rebuild.
"$ENGINE" exec "$CONTAINER" bash -lc 'mkdir -p /root/.config/fish/conf.d && cat > /root/.config/fish/conf.d/99-workspace.fish <<'"'"'EOF'"'"'
# Mirror the overlays /root/.bashrc sources for bash; ros2.fish only handles
# /opt/ros/jazzy, which leaves workspace-built packages unfindable from fish.
if type -q bass
    for overlay in /opt/realsense_ws/install/setup.bash /project/ros_ws/install/setup.bash
        test -f $overlay; and bass source $overlay
    end
end
EOF' || true

# Kick the ROS 2 daemon off now so it has been discovering for a few seconds by
# the time the shell is ready. Super-client discovery over wifi takes well over
# the ~1s window `ros2 node list` spins for on a cold graph -- without this the
# first listing comes back empty and looks like a connection failure.
# On a reused container `ros2 daemon start` is a no-op if one is already up, so
# an existing warm daemon (and its accumulated graph) is left alone.
"$ENGINE" exec "$CONTAINER" bash -lc \
  'source /opt/ros/jazzy/setup.bash && ros2 daemon start >/dev/null 2>&1' || true

echo "Entering ${CONTAINER} (${SHELL_CMD})..."
echo "Check the Husky is visible with:  ros2 node list  /  ros2 topic list"
echo "(give discovery ~10-20s; on a cold graph use 'ros2 node list --no-daemon --spin-time 15')"
exec "$ENGINE" exec -it "$CONTAINER" "$SHELL_CMD"
