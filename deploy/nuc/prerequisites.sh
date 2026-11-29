#!/usr/bin/env bash
# System dependencies for the Intel NUC. Node, Web venv and private SDKs are
# prepared in the individual release, outside the system package manager.
set -euo pipefail
usage() { echo 'Usage: prerequisites.sh --check | --install'; }
case "${1:-}" in --check|--install) mode=$1 ;; -h|--help) usage; exit 0 ;; *) usage >&2; exit 2 ;; esac
[[ $# == 1 ]] || { usage >&2; exit 2; }
source /etc/os-release
[[ $ID == ubuntu && $VERSION_ID == 22.04 && $(dpkg --print-architecture) == amd64 && $(uname -m) == x86_64 ]] || {
    echo 'NUC deployment requires Ubuntu 22.04 amd64.' >&2; exit 1;
}
packages=(
    build-essential binutils cmake git rsync curl ca-certificates xz-utils
    pkg-config python3.10-dev python3.10-venv python3-colcon-common-extensions
    python3-numpy python3-scipy python3-yaml python3-pil python3-open3d python3-psutil
    libpcl-dev libeigen3-dev libopencv-dev libtbb-dev libboost-all-dev
    libgoogle-glog-dev libgflags-dev libyaml-cpp-dev libssl-dev libceres-dev libfmt-dev
    nlohmann-json3-dev pybind11-dev qtbase5-dev
    systemd dbus-user-session iproute2 util-linux procps
    ros-humble-desktop ros-humble-navigation2 ros-humble-nav2-bringup
    ros-humble-robot-localization ros-humble-fast-gicp
    ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-foxglove-bridge
    ros-humble-xacro ros-humble-cv-bridge ros-humble-image-transport ros-humble-gtsam
)
collect_missing() {
    missing=()
    for name in "${packages[@]}"; do
        if [[ $(dpkg-query -W -f='${db:Status-Status}' "$name" 2>/dev/null || true) != installed ]]; then
            missing+=("$name")
        fi
    done
}
collect_missing
if [[ $mode == --install ]] && (( ${#missing[@]} )); then
    sudo_cmd=()
    (( EUID == 0 )) || sudo_cmd=(sudo)
    "${sudo_cmd[@]}" apt-get update
    "${sudo_cmd[@]}" apt-get install -y ca-certificates curl software-properties-common
    "${sudo_cmd[@]}" add-apt-repository -y universe
    if ! apt-cache show ros-humble-ros-base >/dev/null 2>&1; then
        # Official immutable ros-infrastructure/ros-apt-source Jammy release.
        work=$(mktemp -d)
        trap 'rm -f -- "$work/ros2-apt-source.deb"; rmdir -- "$work"' EXIT
        curl -fLSs --retry 3 -o "$work/ros2-apt-source.deb" \
            https://github.com/ros-infrastructure/ros-apt-source/releases/download/1.3.0/ros2-apt-source_1.3.0.jammy_all.deb
        (cd "$work" && echo '110b9a462d55252decb8b7c816f61c2ba0d9890ce5fb93ac504e97cae5860d76  ros2-apt-source.deb' | sha256sum -c -)
        "${sudo_cmd[@]}" dpkg -i "$work/ros2-apt-source.deb"
        "${sudo_cmd[@]}" apt-get update
    fi
    "${sudo_cmd[@]}" apt-get install -y --no-install-recommends "${missing[@]}"
    collect_missing
fi
if (( ${#missing[@]} )); then
    printf 'Missing system packages: %s\n' "${missing[*]}" >&2
    exit 1
fi
echo 'Intel amd64 / Ubuntu 22.04 / ROS Humble system dependencies installed.'
