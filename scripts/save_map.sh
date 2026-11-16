#!/usr/bin/env bash
# Saves the map slam_toolbox is drawing right now. Run it while mapping.launch.py
# is up. Writes room.yaml (size, resolution, origin) and room.pgm (the picture).
# Usage: ./scripts/save_map.sh [name]   default name: room
set -euo pipefail
cd "$(dirname "$0")/.."
name=${1:-room}
mkdir -p ws/src/ros2_car_bringup/maps
# The saver normally waits only 2 s for the map. A fresh shell needs longer to
# find the other nodes, so give it 10 s. No use_sim_time: a fresh shell has no
# /clock yet, and the wait would never count down.
./run.sh bash -ic "ros2 run nav2_map_server map_saver_cli -f ~/ws/src/ros2_car_bringup/maps/$name --ros-args -p save_map_timeout:=10.0"
