#!/usr/bin/env bash
# Downloads and builds everything the project needs. Safe to run again: finished parts are reused.
set -euo pipefail
cd "$(dirname "$0")"

command -v docker >/dev/null || { echo "Docker is not installed."; exit 1; }
docker info >/dev/null 2>&1 || { echo "Docker is not running. Try: sudo systemctl start docker"; exit 1; }

free_gb=$(df --output=avail -BG "$(docker info --format '{{.DockerRootDir}}')" | tail -1 | tr -dc 0-9)
[ "$free_gb" -ge 15 ] || { echo "Need 15 GB free, found ${free_gb} GB."; exit 1; }

mkdir -p ws/src
docker build --build-arg UID="$(id -u)" --build-arg GID="$(id -g)" -t ros2_car:jazzy .

echo "--- Checking the install"
docker run --rm ros2_car:jazzy bash -c '
  set -e
  source /opt/ros/jazzy/setup.bash
  for p in ros_gz_sim ros_gz_bridge nav2_bringup slam_toolbox xacro rviz2 rosbridge_server cv_bridge; do
    ros2 pkg prefix "$p" >/dev/null && echo "ok  $p"
  done
  gz sim --versions
'
echo "Setup finished. Start with: ./run.sh"
