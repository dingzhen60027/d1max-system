#!/usr/bin/env bash
# Independent SDK remote. Does not source ROS or any navigation configuration.
set -euo pipefail

remote_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
sdk_root="${D1MAX_SDK_ROOT:-/home/dndx/d1max/platform/sdk/highlevel_sdk_v0.1.0_charging_v2/ubuntu22.04/RobotSDK-0.1.0-charging_v2-x86_64}"
cxx="${CXX:-c++}"
build_only=false
if [[ "${1:-}" == "--build-only" ]]; then
  build_only=true
  shift
  if (( $# != 0 )); then
    printf '%s\n' '--build-only 不接受其他参数。' >&2
    exit 2
  fi
fi

case "$(uname -m)" in
  x86_64) sdk_arch=x86_64 ;;
  aarch64|arm64) sdk_arch=aarch64 ;;
  *) printf '%s\n' 'SDK 不支持当前 CPU 架构。' >&2; exit 1 ;;
esac
sdk_library="$sdk_root/lib/$sdk_arch/librobot_sdk.so"
if [[ ! -f "$sdk_root/include/robot_sdk/sdk_client.hpp" || ! -f "$sdk_library" ]]; then
  printf '未找到官方 SDK，请设置 D1MAX_SDK_ROOT 为 SDK 根目录。\n当前：%s\n' "$sdk_root" >&2
  exit 1
fi
for command in "$cxx" flock sha256sum find; do
  if ! command -v "$command" >/dev/null; then
    printf '缺少构建工具：%s\n' "$command" >&2
    exit 1
  fi
done

mkdir -p "$remote_root/build"
build_dir="$remote_root/build"
binary="$build_dir/d1max_remote"
# Cache is keyed by source, official ABI headers/library and compiler, not time.
fingerprint="$(
  {
    sha256sum "$remote_root/remote.sh" "$remote_root/src/manual_control.cpp" "$remote_root/src/manual_control_core.hpp" "$remote_root/src/manual_control_engine.hpp"
    find "$sdk_root/include/robot_sdk" -type f -print0 | sort -z | xargs -0 sha256sum
    sha256sum "$sdk_library"
    "$cxx" --version
  } | sha256sum | cut -d ' ' -f 1
)"
(
  flock -w 30 9
  saved=""
  if [[ -f "$build_dir/source.sha256" ]]; then
    saved="$(<"$build_dir/source.sha256")"
  fi
  if [[ ! -x "$binary" || "$saved" != "$fingerprint" ]]; then
    printf '%s\n' '正在编译 SDK 遥控器…' >&2
    output="$(mktemp "$build_dir/d1max_remote.XXXXXX")"
    trap 'if [[ -n "$output" && -f "$output" ]]; then rm -- "$output"; fi' EXIT
    "$cxx" -std=c++17 -O2 -Wall -Wextra -Wpedantic -pthread \
      -isystem "$sdk_root/include" "$remote_root/src/manual_control.cpp" \
      -L "$sdk_root/lib/$sdk_arch" -Wl,-rpath,"$sdk_root/lib/$sdk_arch" \
      -lrobot_sdk -o "$output"
    chmod 755 "$output"
    mv -f -- "$output" "$binary"
    output=""
    printf '%s\n' "$fingerprint" >"$build_dir/source.sha256"
  fi
) 9>"$build_dir/build.lock"

if $build_only; then
  printf '已编译：%s（未连接机器人）\n' "$binary"
  exit 0
fi
exec "$binary" "$@"
