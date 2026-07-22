#!/usr/bin/env bash
#
# Usage:
#
# $ cd ~/your_colcon_ws/src/wb_humanoid_mpc/docker
# $ ./launch_wb_mpc.bash    # Launch the WB Humanoid MPC Docker container
#
# (Cross reference this file with the "run" section of ../.devcontainer/devcontainer.json)
#
set -euo pipefail

# Allow GUI applications
xhost +SI:localuser:root

# Generate Xauthority file for X11 forwarding
XAUTH=/tmp/.docker.xauth
if [ ! -f "${XAUTH}" ]; then
  touch "${XAUTH}"
  xauth nlist "${DISPLAY}" \
    | sed -e 's/^..../ffff/' \
    | xauth -f "${XAUTH}" nmerge -
  chmod a+r "${XAUTH}"
fi

# ROOT_COLCON_WS 
HOST_WS="$(realpath "${PWD}/../../..")"

GPU_ARGS=()
if [ "${ENABLE_NVIDIA_GPU:-0}" = "1" ]; then
  if ! command -v nvidia-container-cli >/dev/null 2>&1 && ! command -v nvidia-container-runtime >/dev/null 2>&1; then
    echo "warning: ENABLE_NVIDIA_GPU=1, but NVIDIA Container Toolkit was not found; starting without --gpus." >&2
  else
    GPU_ARGS=(
      --gpus all
      -e NVIDIA_VISIBLE_DEVICES=all
      -e NVIDIA_DRIVER_CAPABILITIES=all
    )
  fi
elif command -v nvidia-smi >/dev/null 2>&1; then
  echo "info: host NVIDIA GPU detected; set ENABLE_NVIDIA_GPU=1 to request Docker GPU passthrough." >&2
fi

if [ "${ENABLE_NVIDIA_CDI:-0}" = "1" ]; then
  GPU_ARGS=(
    --device nvidia.com/gpu=all
    -e NVIDIA_VISIBLE_DEVICES=all
    -e NVIDIA_DRIVER_CAPABILITIES=all
  )
fi

# Run the container, mounting the entire workspace
docker run --rm -it \
  --name wb-mpc-dev \
  --net host \
  --privileged \
  "${GPU_ARGS[@]}" \
  -u root \
  -e TERM="${TERM:-xterm-256color}" \
  -e COLORTERM="${COLORTERM:-truecolor}" \
  -e DISPLAY \
  -e QT_X11_NO_MITSHM=1 \
  -e XAUTHORITY="${XAUTH}" \
  -e XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/tmp}" \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "${XAUTH}:${XAUTH}:rw" \
  -v "${HOST_WS}:/wb_humanoid_mpc_ws:cached" \
  --workdir /wb_humanoid_mpc_ws \
  wb-humanoid-mpc:dev \
  bash --rcfile /wb_humanoid_mpc_ws/src/wb_humanoid_mpc/docker/container_bashrc

echo "Done."
