#!/usr/bin/env bash
set -eo pipefail

lab="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ "${1:-}" == --docker ]]; then
    shift
    image=aura-lab3:jazzy
    bash "$lab/install_lab3.sh" --docker --if-needed

    graphics=()
    show_rviz=true
    for arg in "$@"; do
        case "$arg" in --no-rviz|--help|-h) show_rviz=false ;; esac
    done
    if "$show_rviz"; then
        if [[ -z "${DISPLAY:-}" || ! -d /tmp/.X11-unix ]]; then
            echo "RViz requires an X11/XWayland display. On WSL, use WSLg." >&2
            exit 1
        fi
        graphics=(--hostname "$(hostname)" -e "DISPLAY=$DISPLAY" -e QT_QPA_PLATFORM=xcb
            -e QT_X11_NO_MITSHM=1 -e LIBGL_ALWAYS_SOFTWARE=1
            --mount "type=bind,src=/tmp/.X11-unix,dst=/tmp/.X11-unix,readonly")
        authority="${XAUTHORITY:-$HOME/.Xauthority}"
        if [[ -r "$authority" ]]; then
            graphics+=(-e XAUTHORITY=/tmp/aura-xauthority
                --mount "type=bind,src=$authority,dst=/tmp/aura-xauthority,readonly")
        fi
    fi

    exec docker run --rm --init --network none --user "$(id -u):$(id -g)" \
        -e HOME=/tmp -e ROS_LOG_DIR=/tmp/aura-ros-logs -e PYTHONDONTWRITEBYTECODE=1 \
        -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e OPENBLAS_NUM_THREADS=1 \
        "${graphics[@]}" --mount "type=bind,src=$lab,dst=/lab,readonly" --workdir /lab \
        "$image" bash -ec 'source /opt/aura-lab3/install/local_setup.bash; exec /usr/bin/python3 -m aura_lab3 "$@"' lab3 "$@"
fi

if [[ ! -r /opt/ros/jazzy/setup.bash || ! -r "$lab/.aura_runtime/install/local_setup.bash" ]]; then
    echo "Run install_lab3.sh first, or use --docker with both Lab 3 scripts." >&2
    exit 1
fi
source /opt/ros/jazzy/setup.bash
source "$lab/.aura_runtime/install/local_setup.bash"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
export OPENBLAS_NUM_THREADS="${AURA_LAB3_BLAS_THREADS:-1}"
cd "$lab"
exec /usr/bin/python3 -m aura_lab3 "$@"
