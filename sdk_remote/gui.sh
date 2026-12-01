#!/usr/bin/env bash
# Qt remote: shared navigation SDK when present, standalone otherwise. No ROS.
set -euo pipefail
remote_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
sdk_root="${D1MAX_SDK_ROOT:-/home/dndx/d1max/platform/sdk/highlevel_sdk_v0.1.0_charging_v2/ubuntu22.04/RobotSDK-0.1.0-charging_v2-x86_64}"
cxx="${CXX:-c++}"
build_only=false
if [[ "${1:-}" == "--build-only" ]]; then
  build_only=true
  shift
  if (( $# != 0 )); then printf '%s\n' '--build-only 不接受其他参数。' >&2; exit 2; fi
fi
for command in "$cxx" pkg-config moc flock sha256sum find; do
  if ! command -v "$command" >/dev/null; then printf '缺少构建工具：%s\n' "$command" >&2; exit 1; fi
done
pkg-config --exists Qt5Widgets Qt5Network || { printf '%s\n' '需要 Qt5 Widgets / Network 开发环境（qtbase5-dev）。' >&2; exit 1; }
case "$(uname -m)" in
  x86_64) sdk_arch=x86_64 ;;
  aarch64|arm64) sdk_arch=aarch64 ;;
  *) printf '%s\n' 'SDK 不支持当前 CPU 架构。' >&2; exit 1 ;;
esac
sdk_library="$sdk_root/lib/$sdk_arch/librobot_sdk.so"
if [[ ! -f "$sdk_root/include/robot_sdk/sdk_client.hpp" || ! -f "$sdk_library" ]]; then
  printf '未找到官方 SDK，请设置 D1MAX_SDK_ROOT。\n当前：%s\n' "$sdk_root" >&2; exit 1
fi
mkdir -p "$remote_root/build"
build_dir="$remote_root/build"
binary="$build_dir/d1max_remote_gui"
sources=(remote_gui.cpp remote_gui_instance.hpp remote_gui_binding.hpp navigation_entry.hpp remote_gui_backend.cpp remote_gui_backend.hpp remote_gui_controller.cpp remote_gui_controller.hpp remote_window.cpp remote_window.hpp manual_control_engine.hpp manual_control_core.hpp)
fingerprint="$(
  {
    sha256sum "$remote_root/gui.sh"
    for source in "${sources[@]}"; do sha256sum "$remote_root/src/$source"; done
    find "$sdk_root/include/robot_sdk" -type f -print0 | sort -z | xargs -0 sha256sum
    sha256sum "$sdk_library"
    pkg-config --modversion Qt5Widgets Qt5Network
    "$cxx" --version
    moc -v 2>&1
  } | sha256sum | cut -d ' ' -f 1
)"
(
  flock -w 60 9
  saved=""
  if [[ -f "$build_dir/gui_source.sha256" ]]; then saved="$(<"$build_dir/gui_source.sha256")"; fi
  if [[ ! -x "$binary" || "$saved" != "$fingerprint" ]]; then
    printf '%s\n' '正在编译 Qt 遥控器…' >&2
    temp_dir="$(mktemp -d "$build_dir/qt-build.XXXXXX")"
    trap 'if [[ -d "$temp_dir" ]]; then find "$temp_dir" -maxdepth 1 -type f -delete; rmdir -- "$temp_dir"; fi' EXIT
    moc "$remote_root/src/remote_gui_backend.hpp" -o "$temp_dir/moc_backend.cpp"
    moc "$remote_root/src/remote_gui_controller.hpp" -o "$temp_dir/moc_controller.cpp"
    moc "$remote_root/src/remote_window.hpp" -o "$temp_dir/moc_window.cpp"
    read -r -a qt_cflags <<<"$(pkg-config --cflags Qt5Widgets Qt5Network)"
    read -r -a qt_libs <<<"$(pkg-config --libs Qt5Widgets Qt5Network)"
    "$cxx" -std=c++17 -O2 -fPIC -Wall -Wextra -Wpedantic -pthread \
      "${qt_cflags[@]}" -isystem "$sdk_root/include" -I "$remote_root/src" \
      "$remote_root/src/remote_gui.cpp" "$remote_root/src/remote_gui_backend.cpp" \
      "$remote_root/src/remote_gui_controller.cpp" "$temp_dir/moc_controller.cpp" \
      "$remote_root/src/remote_window.cpp" "$temp_dir/moc_backend.cpp" "$temp_dir/moc_window.cpp" \
      -L "$sdk_root/lib/$sdk_arch" -Wl,-rpath,"$sdk_root/lib/$sdk_arch" \
      -lrobot_sdk "${qt_libs[@]}" -o "$temp_dir/d1max_remote_gui"
    chmod 755 "$temp_dir/d1max_remote_gui"
    mv -f -- "$temp_dir/d1max_remote_gui" "$binary"
    printf '%s\n' "$fingerprint" >"$build_dir/gui_source.sha256"
  fi
) 9>"$build_dir/gui_build.lock"
if $build_only; then printf '已编译：%s（未连接机器人）\n' "$binary"; exit 0; fi
exec "$binary" "$@"
