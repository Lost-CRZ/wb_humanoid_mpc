#!/usr/bin/env bash
#
# Usage:
#
# $ cd ~/your_colcon_ws/src/wb_humanoid_mpc/docker
# $ ./enter_docker.bash    # Enter an already-running WB Humanoid MPC container
#
set -euo pipefail

CONTAINER_NAME="${WB_MPC_CONTAINER_NAME:-wb-mpc-dev}"
WORKDIR="${WB_MPC_CONTAINER_WORKDIR:-/wb_humanoid_mpc_ws}"
BASHRC="${WB_MPC_CONTAINER_BASHRC:-/wb_humanoid_mpc_ws/src/wb_humanoid_mpc/docker/container_bashrc}"
XAUTH="${WB_MPC_XAUTHORITY:-/tmp/.docker.xauth}"

if ! docker ps --format '{{.Names}}' | grep -Fxq "${CONTAINER_NAME}"; then
  echo "error: container '${CONTAINER_NAME}' is not running." >&2
  echo "Launch it first with: ./launch_wb_mpc.bash" >&2
  exit 1
fi

docker exec -it \
  -e DISPLAY="${DISPLAY:-:0}" \
  -e QT_X11_NO_MITSHM=1 \
  -e XAUTHORITY="${XAUTH}" \
  -e XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/tmp}" \
  --workdir "${WORKDIR}" \
  "${CONTAINER_NAME}" \
  bash --rcfile "${BASHRC}"
