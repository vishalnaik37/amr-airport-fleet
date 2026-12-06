#!/usr/bin/env bash
# Start Isaac Sim with the AMR ROS 2 bridge (tools/isaac_sim_ros2_bridge.py), from any directory, for any user.
#
#   tools/run_isaac_bridge.sh               # Isaac Sim window
#   tools/run_isaac_bridge.sh --headless    # no window; all other options go to isaac_sim_ros2_bridge.py
#
# Isaac Sim is found via $ISAACSIM_PATH (the folder containing python.sh), else the usual install locations.
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
bridge="$script_dir/isaac_sim_ros2_bridge.py"

candidates=()
[[ -n "${ISAACSIM_PATH:-}" ]] && candidates+=("$ISAACSIM_PATH")
candidates+=("$HOME/isaacsim" "/opt/isaacsim" "/isaac-sim")
# Omniverse Launcher installs, newest first
while IFS= read -r d; do candidates+=("$d"); done < <(ls -d "$HOME"/.local/share/ov/pkg/isaac[-_]sim* 2>/dev/null | sort -rV)

isaac_python=""
for dir in "${candidates[@]}"; do
    if [[ -x "$dir/python.sh" ]]; then isaac_python="$dir/python.sh"; break; fi
done

if [[ -z "$isaac_python" ]]; then
    echo "Isaac Sim not found. Set ISAACSIM_PATH to the Isaac Sim folder that contains python.sh, e.g.:" >&2
    echo "  export ISAACSIM_PATH=/path/to/isaacsim" >&2
    [[ -n "${ISAACSIM_PATH:-}" ]] && echo "(ISAACSIM_PATH=$ISAACSIM_PATH has no executable python.sh)" >&2
    exit 1
fi

echo "Using Isaac Sim: ${isaac_python%/python.sh}"

# ROS 2 for the bridge: a sourced system install if there is one, else the Jazzy libraries that come with Isaac Sim
# (e.g. a host without ROS 2 whose ROS 2 side runs in Docker, tools/ros_docker.sh). Both use Fast DDS by default.
if [[ -z "${AMENT_PREFIX_PATH:-}" ]]; then
    isaac_root="${isaac_python%/python.sh}"
    for ros_lib in "$isaac_root/exts/isaacsim.ros2.core/jazzy/lib" "$isaac_root/exts/isaacsim.ros2.bridge/jazzy/lib"; do
        [[ -d "$ros_lib" ]] || continue
        export ROS_DISTRO=jazzy RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
        export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:+$LD_LIBRARY_PATH:}$ros_lib"
        echo "ROS 2: no system install sourced; using Isaac Sim's own Jazzy libraries ($RMW_IMPLEMENTATION)"
        break
    done
fi
exec "$isaac_python" "$bridge" "$@"
