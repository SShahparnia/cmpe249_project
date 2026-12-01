#!/usr/bin/env bash
# Jetson ROS stack in a container (JetPack 7 / Ubuntu 24.04 host, ROS 2 Humble inside).
# Run ON THE JETSON, from the repo clone in the home directory:
#   bash scripts/jetson/ros.sh build     # build the image (first time: needs internet, ~15-30 min)
#   bash scripts/jetson/ros.sh up        # start the container (host network, host pid/ipc)
#   bash scripts/jetson/ros.sh shell     # interactive bash inside, ROS env sourced
#   bash scripts/jetson/ros.sh exec CMD  # run one command inside, ROS env sourced
#   bash scripts/jetson/ros.sh down      # stop and remove the container (image is kept)
#   bash scripts/jetson/ros.sh status
# Host networking: CycloneDDS sees the board's interfaces (USB-C link l4tbr0 = 192.168.55.1).
# Host pid: the power logger's per-process CPU (/proc) sees the ROS nodes as host processes.
# Power rails are read from host sysfs (/sys is visible in the container, read-only).
# See docs/jetson_setup.md.
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
IMAGE=cmpe249-jetson:humble
NAME=cmpe249-jetson
command -v docker >/dev/null || { echo "docker not found" >&2; exit 1; }

case "${1:-}" in
  build)
    docker build -t "$IMAGE" -f "$REPO/docker/jetson/Dockerfile" \
      --build-arg USERNAME="$(id -un)" --build-arg UID="$(id -u)" --build-arg GID="$(id -g)" \
      --build-arg REPO="$REPO" "$REPO/docker/jetson" ;;
  up)
    docker rm -f "$NAME" >/dev/null 2>&1 || true
    docker run -d --name "$NAME" --init \
      --network host --ipc host --pid host \
      -e EB_IFACE="${EB_IFACE:-l4tbr0}" \
      -e EB_PEERS="${EB_PEERS-192.168.55.100 192.168.55.1}" \
      -v "$REPO:$REPO" \
      -v "$HOME/.ssh:$HOME/.ssh:ro" \
      -v /etc/localtime:/etc/localtime:ro \
      -v /var/lib/nvpmodel:/var/lib/nvpmodel:ro \
      -v "$(readlink -f /etc/nvpmodel.conf)":/etc/nvpmodel.conf:ro \
      -w "$REPO" "$IMAGE" >/dev/null
    echo "container $NAME up (EB_IFACE=${EB_IFACE:-l4tbr0}, EB_PEERS=${EB_PEERS-192.168.55.100 192.168.55.1})" ;;
  shell)  docker exec -it "$NAME" bash ;;   # interactive bash sources ~/.bashrc -> ros_env.sh
  exec)   shift; docker exec "$NAME" bash -c "source $REPO/scripts/ros_env.sh; $*" ;;
  down)   docker rm -f "$NAME" ;;
  status) docker ps -a --filter "name=^${NAME}$" ;;
  *) sed -n '2,13p' "$0"; exit 1 ;;
esac
