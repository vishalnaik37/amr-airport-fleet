#!/usr/bin/env bash
# Run one problem scenario (task T14) end to end: Isaac Sim (headless, recording) with the scenario's world events,
# Nav2 + Open-RMF for its robots, fleet_monitor, and scenario_runner (bag runs, belt events). Writes a report.
#
#   tools/run_scenario.sh blocked_aisle                       # src/amr_fleet_tasks/scenarios/blocked_aisle.yaml
#   tools/run_scenario.sh my_case.yaml --out /tmp/my_case     # any scenario file, other output folder
#   tools/run_scenario.sh belt_stopped --no-record --timeout 3600
#   tools/run_scenario.sh belt_stopped --docker                 # ROS 2 side in Docker (tools/ros_docker.sh build first)
#   tools/run_scenario.sh robot_breakdown --rviz                # also show the fleet in RViz while it runs
#
# Output (default docs/results/t14_scenarios/<name>/): index.html and results.json (fleet_monitor, with the scenario's
# events and ground-truth closest approaches), sim_events.jsonl (Isaac Sim), fleet_events.jsonl (scenario_runner),
# <name>.mp4 (chase camera following the robot at work + the scenario's fixed camera, 4x speed). Raw logs and the full-speed video
# go to --logs (default /tmp/run_scenario_<name>).
#
# Needs Isaac Sim (tools/run_isaac_bridge.sh) and a built workspace: colcon build on the host, or with --docker the
# container's (tools/ros_docker.sh build; the host then needs no ROS 2). Refuses to start while another Isaac Sim
# bridge or fleet bringup is running. Every process it starts runs in its own process group (with --docker, the ROS 2
# commands in their own named containers), and only those are stopped at the end (also on Ctrl-C).
set -uo pipefail

ws="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
usage() { sed -n '2,20p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit "${1:-0}"; }
[[ $# -ge 1 ]] || usage 1
[[ "$1" == "-h" || "$1" == "--help" ]] && usage 0
scenario="$1"; shift
out=""; logs=""; record=1; timeout=4500; docker=0; rviz=false
while [[ $# -gt 0 ]]; do
  case "$1" in
    --out) out="$2"; shift 2 ;;
    --logs) logs="$2"; shift 2 ;;
    --no-record) record=0; shift ;;
    --docker) docker=1; shift ;;
    --rviz) rviz=true; shift ;;
    --timeout) timeout="$2"; shift 2 ;;
    -h|--help) usage 0 ;;
    *) echo "unknown option $1" >&2; usage 1 ;;
  esac
done
file="$scenario"
[[ -f "$file" ]] || file="$ws/src/amr_fleet_tasks/scenarios/${scenario%.yaml}.yaml"
[[ -f "$file" ]] || { echo "no scenario $scenario (not a file, not in src/amr_fleet_tasks/scenarios)" >&2; exit 1; }
file="$(realpath "$file")"

if [[ $docker == 0 ]]; then
  set +u; source /opt/ros/jazzy/setup.bash; source "$ws/install/setup.bash"; set -u
else
  docker image inspect amr_fleet_ros:jazzy > /dev/null 2>&1 || {
    echo "no amr_fleet_ros:jazzy image: run  tools/ros_docker.sh build  first" >&2; exit 1; }
fi
# scenario settings, read with the same loader the bridge and the runner use
eval "$(PYTHONPATH="$ws/src/amr_fleet_tasks" python3 - "$file" <<'EOF'
import shlex, sys
from amr_fleet_tasks import scenarios
sc = scenarios.load(sys.argv[1])
v = sc.get('record_view')
for k, val in {'name': sc['name'], 'title': sc['title'], 'description': ' '.join(sc['description'].split()),
               'robot_ids': ','.join(map(str, sc['robots'])),
               'robot_names': ','.join(f'iw_hub_{r}' for r in sc['robots']),
               'avatars': ','.join(sc['avatars']), 'record_robot': sc['record_robot'],
               'record_view': ','.join(f'{x:g}' for x in v) if v else 'above',
               'n_tasks': len(sc['tasks']), 'n_robots': len(sc['robots'])}.items():
    print(f'{k}={shlex.quote(str(val))}')
EOF
)" || { echo "cannot read $file" >&2; exit 1; }
out="${out:-$ws/docs/results/t14_scenarios/$name}"
logs="${logs:-/tmp/run_scenario_$name}"
mkdir -p "$out" "$logs"
sim_events="$out/sim_events.jsonl"; fleet_events="$out/fleet_events.jsonl"
rm -f "$sim_events" "$fleet_events" "$logs/stop"
say() { echo "[$(date +%H:%M:%S)] $*"; }

if pgrep -f "isaac_sim_ros2_bridge.py|fleet_bringup.launch.py|fleet.launch.py" > /dev/null; then
  echo "another Isaac Sim bridge or fleet bringup is running; stop it first" >&2; exit 1
fi

groups=(); containers=()
start() {   # start <log> <command...>: run in a new process group, remember it
  local log="$1"; shift
  setsid "$@" > "$log" 2>&1 &
  local pid=$!
  groups+=("$pid"); containers+=("-")
  LAST=$pid
}
n_ros=0
start_ros() {   # start_ros <log> <command...>: a ROS 2 command, on the host or (--docker) in its own container
  local log="$1"; shift
  if [[ $docker == 0 ]]; then start "$log" "$@"; return; fi
  n_ros=$((n_ros + 1))
  local name="amr_scenario_$$_$n_ros"
  start "$log" env AMR_DOCKER_NAME="$name" AMR_DOCKER_MOUNTS="$docker_mounts" "$ws/tools/ros_docker.sh" "$@"
  containers[-1]="$name"
  LAST_CONTAINER=$name
}
stop_container() {   # stop_container <name>: SIGINT (ros2 launch shuts its nodes down), then remove it
  local c="$1"
  [[ "$c" == "-" ]] && return 0
  docker kill -s INT "$c" > /dev/null 2>&1 || return 0
  for _ in $(seq 1 20); do
    [[ "$(docker inspect -f '{{.State.Running}}' "$c" 2> /dev/null)" == "true" ]] || break; sleep 1
  done
  docker rm -f "$c" > /dev/null 2>&1 || true
}
ros_once() {   # ros_once <command...>: a short ROS 2 command in the foreground
  if [[ $docker == 0 ]]; then "$@"; else AMR_DOCKER_MOUNTS="$docker_mounts" "$ws/tools/ros_docker.sh" "$@"; fi
}
# The container sees the workspace only; also mount the output folder and the scenario file's folder if outside it
docker_mounts=""
for dir in "$(realpath -m "$out")" "$(dirname "$(realpath -m "$file")")"; do
  [[ "$dir/" == "$ws/"* ]] || docker_mounts+="${docker_mounts:+:}$dir"
done
stop_group() {   # stop_group <pgid>: SIGINT, then SIGTERM, then SIGKILL the whole group
  local g="$1"
  kill -0 -- "-$g" 2> /dev/null || return 0
  kill -INT -- "-$g" 2> /dev/null
  for _ in $(seq 1 15); do kill -0 -- "-$g" 2> /dev/null || return 0; sleep 1; done
  kill -TERM -- "-$g" 2> /dev/null
  for _ in $(seq 1 10); do kill -0 -- "-$g" 2> /dev/null || return 0; sleep 1; done
  kill -KILL -- "-$g" 2> /dev/null
}
cleanup() {
  for ((i=${#groups[@]}-1; i>=0; i--)); do stop_container "${containers[$i]}"; stop_group "${groups[$i]}"; done
  groups=(); containers=()
}
trap 'say "interrupted"; touch "$logs/stop"; cleanup; exit 130' INT TERM

say "scenario $name: $title (robots $robot_names${avatars:+, avatars $avatars}); output $out, logs $logs$([[ $docker == 1 ]] && echo '; ROS 2 side in Docker')"

# 1. Isaac Sim with the scenario's world events (and the recording)
isaac_args=(--headless --robots "$robot_ids" --scenario "$file" --scenario-log "$sim_events")
if [[ -n "$avatars" ]]; then isaac_args+=(--avatars "$avatars"); else isaac_args+=(--no-avatars); fi
if [[ $record == 1 ]]; then
  isaac_args+=(--record "$logs/full.mp4" --record-robot "$record_robot" --record-overview "$record_view"
               --record-fps 10 --record-stop-file "$logs/stop" --record-max-seconds 7200)
fi
start "$logs/isaac.log" "$ws/tools/run_isaac_bridge.sh" "${isaac_args[@]}"
isaac=$LAST
ready='Isaac Sim ROS 2 bridge ready'; [[ $record == 1 ]] && ready='^recording '
until grep -q "$ready" "$logs/isaac.log"; do
  kill -0 "$isaac" 2> /dev/null || { say "Isaac Sim exited early (see $logs/isaac.log)"; cleanup; exit 1; }
  sleep 3
done
say "Isaac Sim playing"

# 2. fleet_monitor (the RMF API server stand-in)
start_ros "$logs/monitor.log" ros2 run amr_fleet_tasks fleet_monitor --out "$out" --tasks "$n_tasks" --still 30 \
  --settle 10 --timeout "$timeout" --events "$sim_events" --events "$fleet_events" --title "$title" \
  --description "$description"
monitor=$LAST
sleep 2

# 3. Nav2 + Open-RMF; a Nav2 bringup sometimes aborts on start (lifecycle timeouts): relaunch up to 3 times
wait_nav() {   # 0 = every stack active, 1 = a bringup aborted, died or hung (not active after 5 min)
  local deadline=$((SECONDS + 300))
  until [[ "$(grep -c 'Managed nodes are active' "$1")" -ge $2 ]]; do
    grep -q 'Aborting bringup' "$1" && return 1
    kill -0 "$3" 2> /dev/null || return 1
    [[ $SECONDS -ge $deadline ]] && return 1
    sleep 3
  done
}
for try in 1 2 3; do
  start_ros "$logs/fleet.log" ros2 launch amr_fleet_bringup fleet_bringup.launch.py robots:="$robot_names" rviz:=$rviz \
    keepout:=false map:="$ws/src/amr_navigation/maps/airport.yaml" server_uri:=ws://localhost:7878
  fleet=$LAST
  wait_nav "$logs/fleet.log" $((2 * n_robots + 1)) "$fleet" && break
  say "Nav2 bringup aborted or hung (try $try); relaunching"
  cp "$logs/fleet.log" "$logs/fleet_abort$try.log"
  [[ $docker == 1 ]] && stop_container "$LAST_CONTAINER"
  stop_group "$fleet"; sleep 5
  [[ $try == 3 ]] && { say "Nav2 did not come up"; touch "$logs/stop"; cleanup; exit 1; }
done
for _ in $(seq 1 60); do
  [[ "$(grep -c 'joined RMF' "$logs/fleet.log")" -ge $n_robots ]] && break; sleep 3
done
say "Nav2 active; $(grep -c 'joined RMF' "$logs/fleet.log")/$n_robots robots joined Open-RMF"
sleep 10

# 4. the scenario's bag runs and fleet-side events
start_ros "$logs/runner.log" ros2 run amr_fleet_tasks scenario_runner "$file" --log "$fleet_events"
say "scenario_runner started"

# 5. wait for the bag runs to finish (or the timeout), then stop the recording and everything else
while kill -0 "$monitor" 2> /dev/null; do sleep 5; done
say "$(grep -E 'done:|timeout' "$logs/monitor.log" | sed 's/fleet_monitor: //' | tail -2 | tr '\n' ' ')"
touch "$logs/stop"
for _ in $(seq 1 120); do kill -0 "$isaac" 2> /dev/null || break; sleep 2; done
cleanup
say "$(grep '^recorded ' "$logs/isaac.log" || echo 'no video')"

# 6. report again with Isaac Sim's last events (closest approaches), and a 4x video for the results
ros_once ros2 run amr_fleet_tasks fleet_monitor --out "$out" --rebuild --events "$sim_events" --events "$fleet_events" \
  > "$logs/rebuild.log" 2>&1 && say "report: $out/index.html"
if [[ $record == 1 && -s "$logs/full.mp4" ]]; then
  ffmpeg -y -loglevel error -i "$logs/full.mp4" -vf "setpts=0.25*PTS" -r 30 -an -c:v libx264 -preset medium \
    -crf 28 -pix_fmt yuv420p -movflags +faststart "$out/$name.mp4" && say "video: $out/$name.mp4 (4x)"
fi
say "finished"
