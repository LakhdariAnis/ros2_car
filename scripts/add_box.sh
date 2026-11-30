#!/usr/bin/env bash
# Drops a new box (0.6 x 0.6 m, 1.0 m tall) into the running garage world. It is
# taller than the lidar beam (~0.62 m up), or the lidar would not see it. Not on the saved
# map, so the lidar has to find it and Nav2 has to drive round it.
# Usage: ./scripts/add_box.sh            box at obstacle_spot from worlds/garage.yaml
#        ./scripts/add_box.sh X Y        box at X, Y (metres, world frame)
# Run it again for more boxes: each one gets its own name.
set -euo pipefail
cd "$(dirname "$0")/.."
if [ $# -eq 2 ]; then
  x=$1; y=$2
elif [ $# -eq 0 ]; then
  read -r x y < <(./run.sh bash -ic "python3 -c \"
import yaml
s = yaml.safe_load(open('/home/dev/ws/src/ros2_car_description/worlds/garage.yaml'))['obstacle_spot']
print(s['x'], s['y'])\"" 2>/dev/null | tail -1)
else
  echo "Usage: $0 [X Y]" >&2; exit 1
fi
name="box_$(date +%s)"
sdf="<sdf version='1.9'><model name='$name'><static>true</static><pose>$x $y 0.5 0 0 0</pose><link name='l'><collision name='c'><geometry><box><size>0.6 0.6 1.0</size></box></geometry></collision><visual name='v'><geometry><box><size>0.6 0.6 1.0</size></box></geometry><material><ambient>0.9 0.4 0.1 1</ambient><diffuse>0.9 0.4 0.1 1</diffuse></material></visual></link></model></sdf>"
# The sdf goes in as an argument, so no quote has to survive two shells.
./run.sh bash -c '
if gz service -s /world/garage/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean \
     --timeout 3000 --req "sdf: \"$1\"" 2>&1 | grep -q "data: true"; then
  echo "Box $2 placed at $3, $4"
else
  echo "Could not place the box. Is Gazebo running?" >&2; exit 1
fi' _ "$sdf" "$name" "$x" "$y" 2>&1 | grep -v -e '^groups' -e 'Graphics:'
exit "${PIPESTATUS[0]}"
