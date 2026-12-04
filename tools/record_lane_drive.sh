#!/usr/bin/env bash
# Record a video of one AMR driving along the Open-RMF lanes in the v5 airport scene.
#
#   tools/record_lane_drive.sh                          # iw_hub_1: its bay -> C3_load
#   tools/record_lane_drive.sh 7 A1_load                # iw_hub_7 to stand A1
#   tools/record_lane_drive.sh 1 makeup_1 out.mp4       # any nav graph waypoint, any output file
#
# Starts Isaac Sim headless with only that robot and no avatars (isaac_sim_ros2_bridge.py --record), drives the robot
# along the shortest lane route with lane_drive.py (no Nav2 / Open-RMF), and stops recording when it arrives.
# Output: docs/results/lane_drive/iw_hub_<id>_<goal>.mp4 (chase camera | view from above), at simulation speed.
set -eo pipefail

id="${1:-1}"
goal="${2:-C3_load}"
ws="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
out="${3:-$ws/docs/results/lane_drive/iw_hub_${id}_${goal}.mp4}"
overview="${OVERVIEW:-above}"   # second view: above (follows the robot) or a fixed camera "ex,ey,ez,tx,ty,tz"

source /opt/ros/jazzy/setup.bash
source "$ws/install/setup.bash"
done_file="$(mktemp -u "${TMPDIR:-/tmp}/lane_drive_done_XXXXXX")"
log="$(mktemp "${TMPDIR:-/tmp}/lane_drive_isaac_XXXXXX.log")"

"$ws/tools/run_isaac_bridge.sh" --headless --robots "$id" --no-avatars \
    --record "$out" --record-robot "$id" --record-overview "$overview" --record-stop-file "$done_file" \
    >"$log" 2>&1 &
isaac=$!
trap 'kill $isaac 2>/dev/null; rm -f "$done_file"' EXIT
echo "Isaac Sim starting (log: $log) ..."
until grep -q "^recording " "$log"; do
    if ! kill -0 $isaac 2>/dev/null; then echo "Isaac Sim exited early:"; tail -20 "$log"; exit 1; fi
    sleep 2
done
grep "^recording \|^opening " "$log"

ros2 run amr_navigation lane_drive.py --robot "iw_hub_$id" --goal "$goal" --done-file "$done_file"

echo "waiting for Isaac Sim to finish the video ..."
wait $isaac || true
trap - EXIT
rm -f "$done_file"
grep "^recorded " "$log" || { echo "no video recorded; see $log"; exit 1; }
