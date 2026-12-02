#!/usr/bin/env bash
# Records the talk film footage, headless (simulation only: Gazebo + ROS 2), no window opens.
#   ./film_record.sh --stills          one test picture per camera, all 5 scenarios
#   ./film_record.sh                   all 5 scenarios, one 1920x1080 30 fps mp4 per camera
#   ./film_record.sh station lost      only these scenarios (works with --stills too)
# Output: ws/recordings/film/<scenario>/<camera>.mp4 and ws/recordings/film/done.txt.
# If frames are lost (more than 2 % missing), the scenario is run again with Gazebo slowed down.
set -uo pipefail
cd "$(dirname "$0")"
stills=false
[ "${1:-}" = "--stills" ] && { stills=true; shift; }
scenarios=("$@"); [ ${#scenarios[@]} -eq 0 ] && scenarios=(map station obstacle lost lost_aruco)
film=ws/recordings/film
mkdir -p "$film"
summary=()
total_start=$SECONDS

for s in "${scenarios[@]}"; do
  dir=$film/$s
  verdict=FAIL; frames="no frames"
  for rtf in 1.0 0.5 0.25; do
    rm -rf "$dir"; mkdir -p "$dir"
    echo "== $s (stills=$stills, real-time factor $rtf)"
    start=$SECONDS
    ./run.sh env ROS_DOMAIN_ID=42 GZ_PARTITION=film bash -ic \
      "ros2 launch ros2_car_bringup film.launch.py scenario:=$s stills:=$stills rtf:=$rtf" \
      > "$dir/run.log" 2>&1
    took=$((SECONDS - start))
    verdict=$(grep -E '^(\[[^]]*\] )?(PASS|FAIL) ' "$dir/run.log" | grep -oE '(PASS|FAIL)' | tail -1)
    verdict=${verdict:-FAIL}
    if $stills; then
      [ -f "$dir/map.mp4" ] && ffmpeg -nostdin -v error -y -sseof -1 -i "$dir/map.mp4" -frames:v 1 -update 1 "$dir/stills/map.jpg"
      frames="$(ls "$dir/stills" 2>/dev/null | wc -l) stills"; break
    fi
    # frame check: every camera must hold simulation seconds x 30 frames, give or take 2 %
    frames=$(awk '{d=$2-$3; if(d<0)d=-d; p=($3>0)?100*d/$3:100; if(p>2)bad=1; printf "%s %d/%d (%.1f%%) ", $1,$2,$3,p} END{if(NR==0)bad=1; print (bad?"FRAMES-OFF":"frames-ok")}' "$dir/frames.txt" 2>/dev/null || echo "no frames FRAMES-OFF")
    [[ $frames != *FRAMES-OFF* ]] && break
    echo "   frames lost ($frames), slowing Gazebo down"
  done
  line="$s $verdict real-time-factor=$rtf took=${took}s $frames"
  echo "$line"; summary+=("$line")
done

$stills || { printf '%s\n' "${summary[@]}" > "$film/done.txt"; echo "total $((SECONDS - total_start)) s" >> "$film/done.txt"; }
printf '%s\n' "${summary[@]}"
