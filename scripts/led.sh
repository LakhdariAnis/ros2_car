#!/usr/bin/env bash
# Changes the car's LED colour by hand while Gazebo runs: the two underglow
# strips and the 5 floor lamps. The LED strips painted in the body mesh stay cyan.
# Usage: ./scripts/led.sh <cyan|white|green|amber|purple|red|off>
set -euo pipefail
cd "$(dirname "$0")/.."
case "${1:-}" in
  cyan)   rgb="0.18 0.77 0.9" ;;
  white)  rgb="1 1 1" ;;
  green)  rgb="0 1 0.2" ;;
  amber)  rgb="1 0.6 0" ;;
  purple) rgb="0.6 0.2 1" ;;
  red)    rgb="1 0 0" ;;
  off)    rgb="0 0 0" ;;
  *) echo "Usage: $0 <cyan|white|green|amber|purple|red|off>" >&2; exit 1 ;;
esac
read -r r g b <<<"$rgb"
col="r: $r g: $g b: $b a: 1"
# The strips are found by their visual ids; ask the scene so no id is hard-coded.
./run.sh bash -ic "
set -e
w=/world/garage
ids=\$(gz service -s \$w/scene/info --reqtype gz.msgs.Empty --reptype gz.msgs.Scene --timeout 3000 --req '' \
  | awk '/name: \".*underglow_visual/ {n=1} n && /id:/ {print \$2; n=0}')
[ -n \"\$ids\" ] || { echo 'No underglow found. Is Gazebo running?' >&2; exit 1; }
for id in \$ids; do
  gz service -s \$w/visual_config --reqtype gz.msgs.Visual --reptype gz.msgs.Boolean --timeout 3000 \
    --req \"id: \$id material { ambient { $col } diffuse { $col } emissive { $col } }\" >/dev/null
done
for l in glow_front_left glow_front_right glow_rear_left glow_rear_right glow_middle; do
  gz service -s \$w/light_config --reqtype gz.msgs.Light --reptype gz.msgs.Boolean --timeout 3000 \
    --req \"name: '\$l' diffuse { $col }\" >/dev/null
done
echo 'LED: $1'
" 2>&1 | grep -v -e '^groups' -e 'Graphics:' -e 'terminal process group' -e 'no job control'
