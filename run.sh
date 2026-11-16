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

# Stop with a clear message if Docker is not running, instead of a confusing error later.
runtimes=$(docker info --format '{{range $k, $v := .Runtimes}}{{$k}} {{end}}') \
  || { echo "Docker is not running. Start it with: sudo systemctl start docker" >&2; exit 1; }

# Use the Nvidia card when it is switched on and Docker can hand it to the container.
# The two PRIME settings make OpenGL draw on Nvidia instead of Intel.
graphics=intel
if nvidia-smi -L >/dev/null 2>&1 && [[ " $runtimes" == *" nvidia "* ]]; then
  graphics=nvidia
  gpu+=(--gpus all -e __NV_PRIME_RENDER_OFFLOAD=1 -e __GLX_VENDOR_LIBRARY_NAME=nvidia)
fi
echo "Graphics: $graphics" >&2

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
