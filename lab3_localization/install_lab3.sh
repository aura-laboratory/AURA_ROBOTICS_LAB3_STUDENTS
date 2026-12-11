#!/usr/bin/env bash
set -eo pipefail
lab="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

if [[ "${1:-}" == --docker && ( $# -eq 1 || ( $# -eq 2 && "$2" == --if-needed ) ) ]]; then
    if ! command -v docker >/dev/null || ! docker info >/dev/null 2>&1; then
        echo "Start Docker Engine or enable Docker Desktop integration for this WSL2 distro." >&2
        exit 1
    fi
    cd "$lab"
    image=aura-lab3:jazzy
    label=org.aura.lab3.build-inputs
    # Hash only the inputs baked into the image. Python sources are bind-mounted.
    digest="$(find Dockerfile .dockerignore interfaces rviz_plugin -type f -print0 |
        LC_ALL=C sort -z | xargs -0 sha256sum | sha256sum | cut -d' ' -f1)"
    if [[ "${2:-}" == --if-needed ]]; then
        installed="$(docker image inspect --format "{{ index .Config.Labels \"$label\" }}" "$image" 2>/dev/null || true)"
        if [[ "$installed" == "$digest" ]]; then exit 0; fi
        echo "Building the Lab 3 image for this checkout."
    fi
    exec docker build --label "$label=$digest" -t "$image" -f Dockerfile .
elif [[ $# -gt 0 ]]; then
    echo "Usage: $0 [--docker]" >&2
    exit 2
fi

if [[ ! -r /opt/ros/jazzy/setup.bash ]]; then
    echo "Install ROS 2 Jazzy first, or run this script with --docker." >&2
    exit 1
fi
sudo apt-get update
sudo apt-get install -y qtbase5-dev ros-jazzy-rviz-common ros-jazzy-pluginlib python3-numpy ros-jazzy-rviz2 ros-jazzy-message-filters ros-jazzy-rosidl-default-generators python3-colcon-common-extensions
mkdir -p "$lab/.aura_runtime"
cd "$lab/.aura_runtime"
source /opt/ros/jazzy/setup.bash
colcon --log-base log build --base-paths "$lab/interfaces" "$lab/rviz_plugin" --packages-up-to aura_lab3_rviz
source install/local_setup.bash
/usr/bin/python3 -c 'from aura_lab3_msgs.msg import BeamObservation, SensorFrame; SensorFrame(left_delta_rad=0.0, right_delta_rad=0.0, beams=[BeamObservation()])'
