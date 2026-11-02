#!/usr/bin/env bash
# Opens a shell in the ROS 2 container, or runs a command: ./run.sh gz sim shapes.sdf
# Run it again in another terminal for a second shell.
set -euo pipefail
cd "$(dirname "$0")"

tty_flag=(); [ -t 0 ] && tty_flag=(-it)

# The container user needs the host's group to use the GPU devices.
gpu=()
if [ -d /dev/dri ]; then
  gpu=(--device /dev/dri)
  for g in $(stat -c %g /dev/dri/* 2>/dev/null | sort -u); do gpu+=(--group-add "$g"); done
fi

# Host network is what ROS 2 and Gazebo need to talk across containers.
# The two LOCALHOST settings keep them off your Wi-Fi.
exec docker run --rm "${tty_flag[@]}" "${gpu[@]}" \
  --net=host --ipc=host \
  -e DISPLAY="${DISPLAY:-:0}" \
  -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  -e GZ_IP=127.0.0.1 \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v "$PWD/ws:/home/dev/ws" \
  ros2_car:jazzy "${@:-bash}"
