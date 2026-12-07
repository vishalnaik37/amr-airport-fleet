#!/usr/bin/env bash
# Container entrypoint: prepare the workspace volumes, drop to the host user, source ROS 2 and the workspace, run the
# command. Started as root by docker compose (see compose.yaml); everything else runs as HOST_UID:HOST_GID.
set -e
ws="${AMR_WS:?AMR_WS (the workspace path) is not set; start the container with tools/ros_docker.sh}"

if [ "$(id -u)" = 0 ] && [ -n "${HOST_UID:-}" ]; then
    # build/, install/ and log/ are Docker volumes, created root-owned: hand them to the host user once
    for d in build install log; do
        mkdir -p "$ws/$d"
        [ "$(stat -c %u "$ws/$d")" = "$HOST_UID" ] || chown "$HOST_UID:${HOST_GID:-$HOST_UID}" "$ws/$d"
    done
    home="$(getent passwd "$HOST_UID" | cut -d: -f6)"
    export HOME="${home:-/tmp}" USER="$(getent passwd "$HOST_UID" | cut -d: -f1)"
    # the user's groups, plus the groups owning the GPU device nodes if the host passed /dev/dri (OpenGL for RViz)
    groups="$(id -G "$HOST_UID" 2> /dev/null | tr ' ' ',')"
    for dev in /dev/dri/card* /dev/dri/renderD*; do
        [ -e "$dev" ] && groups="${groups:+$groups,}$(stat -c %g "$dev")"
    done
    exec setpriv --reuid="$HOST_UID" --regid="${HOST_GID:-$HOST_UID}" --groups="${groups:-${HOST_GID:-$HOST_UID}}" \
        "$0" "$@"
fi

export ROS_LOG_DIR="${ROS_LOG_DIR:-$ws/log/ros}"
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/tmp/runtime-$(id -u)}"
mkdir -p -m 700 "$XDG_RUNTIME_DIR"
set +u
source /opt/ros/jazzy/setup.bash
if [ -f "$ws/install/setup.bash" ]; then
    source "$ws/install/setup.bash"
elif [ "${1:-}" != "colcon" ]; then
    echo "amr_fleet container: the workspace is not built in the container yet: run  tools/ros_docker.sh build" >&2
fi
cd "$ws"
exec "$@"
