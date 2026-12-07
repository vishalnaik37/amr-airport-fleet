#!/usr/bin/env bash
# The ROS 2 Jazzy side of the fleet in Docker (docker/compose.yaml); Isaac Sim stays on the host.
#
#   tools/ros_docker.sh build                 # build the image, then the workspace (colcon) inside it; once, and after
#                                             # changing package.xml dependencies
#   tools/ros_docker.sh colcon build [args]   # rebuild the workspace after code changes
#   tools/ros_docker.sh shell                 # a shell in the container, ROS 2 and the workspace sourced
#   tools/ros_docker.sh <command...>          # any command in the container, e.g.
#       tools/ros_docker.sh ros2 launch amr_fleet_bringup fleet_bringup.launch.py robots:=iw_hub_1,iw_hub_2
#       tools/ros_docker.sh ros2 run amr_fleet_tasks dispatch_bag_run --type departure --stand B2
#   tools/ros_docker.sh clean                 # delete the container's colcon output (Docker volumes)
#
# The workspace is mounted at its own path, so paths are the same inside and outside the container. The container
# uses the host network and IPC (DDS reaches Isaac Sim on the host) and runs as you. ROS_DOMAIN_ID,
# RMW_IMPLEMENTATION (default rmw_fastrtps_cpp, as Isaac Sim) and FASTDDS_BUILTIN_TRANSPORTS (e.g. UDPv4 if shared
# memory gives trouble) are passed through. AMR_DOCKER_NAME names the container and AMR_DOCKER_MOUNTS (folders
# separated by ':') mounts more host folders at their own paths, e.g. an output folder outside the workspace (both
# used by tools/run_scenario.sh).
# RViz needs the display opened to the container once per login:  xhost +SI:localuser:$(id -un)
set -euo pipefail

ws="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export AMR_WS="$ws" HOST_UID="$(id -u)" HOST_GID="$(id -g)"
compose=(docker compose -f "$ws/docker/compose.yaml")
[[ -d /dev/dri ]] && compose+=(-f "$ws/docker/compose.dri.yaml")   # GPU OpenGL for RViz

usage() { sed -n '2,19p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }

run() {   # run <command...> in a fresh container (removed afterwards)
  local opts=(--rm)
  [[ -t 0 && -t 1 ]] || opts+=(-T)                     # no TTY when run from a script / in the background
  [[ -n "${AMR_DOCKER_NAME:-}" ]] && opts+=(--name "$AMR_DOCKER_NAME")
  local dir mounts
  IFS=: read -ra mounts <<< "${AMR_DOCKER_MOUNTS:-}"
  for dir in "${mounts[@]}"; do
    [[ -n "$dir" ]] || continue
    dir="$(realpath -m "$dir")"; mkdir -p "$dir"
    opts+=(-v "$dir:$dir")
  done
  exec "${compose[@]}" run "${opts[@]}" ros "$@"
}

case "${1:-}" in
  ""|-h|--help) usage ;;
  build)
    shift
    "${compose[@]}" build "$@"
    "$0" colcon build
    echo "amr_fleet_ros:jazzy built and the workspace built in it; try:  tools/ros_docker.sh shell"
    ;;
  shell) shift; run bash "$@" ;;
  clean) "${compose[@]}" down --volumes ;;
  *) run "$@" ;;
esac
