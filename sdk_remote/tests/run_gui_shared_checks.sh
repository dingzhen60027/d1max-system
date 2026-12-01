#!/usr/bin/env bash
# Exercise only temporary IPC endpoints and the offline fake SDK.
set -euo pipefail
test_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
sdk_default='/home/dndx/d1max/platform/sdk/highlevel_sdk_v0.1.0_charging_v2/ubuntu22.04/RobotSDK-0.1.0-charging_v2-x86_64'
sdk_include="${ROBOT_SDK_INCLUDE:-${D1MAX_SDK_ROOT:-$sdk_default}/include}"
shared_check_build="$(mktemp -d -t d1manual-shared-checks.XXXXXXXX)"
cleanup(){
  find "$shared_check_build" -maxdepth 1 -type f -delete
  rmdir -- "$shared_check_build"
}
trap cleanup EXIT
for source in remote_gui_backend remote_gui_controller remote_window; do
  moc "$test_root/src/$source.hpp" -o "$shared_check_build/moc_$source.cpp"
done
moc "$test_root/tests/test_gui_shared.cpp" -o "$shared_check_build/test_gui_shared.moc"
read -r -a qt_flags <<<"$(pkg-config --cflags --libs Qt5Widgets Qt5Network Qt5Test)"
"${CXX:-g++}" -std=c++17 -O1 -Wall -Wextra -Wno-unused-parameter -Wno-unused-function \
  -pthread -fPIC -I"$sdk_include" -I"$shared_check_build" \
  "$test_root/tests/test_gui_shared.cpp" "$test_root/src/remote_gui_controller.cpp" \
  "$test_root/src/remote_gui_backend.cpp" "$test_root/src/remote_window.cpp" \
  "$shared_check_build/moc_remote_gui_controller.cpp" "$shared_check_build/moc_remote_gui_backend.cpp" \
  "$shared_check_build/moc_remote_window.cpp" "$test_root/tests/test_fake_sdk.cpp" \
  -Wl,--wrap=open "${qt_flags[@]}" -o "$shared_check_build/test_gui_shared"
dependencies="$(ldd "$shared_check_build/test_gui_shared")"
if [[ "${dependencies,,}" == *robot_sdk* || "${dependencies,,}" == *robotsdk* ]]; then
  printf 'Refusing shared test linked to a vendor SDK:\n%s\n' "$dependencies" >&2
  exit 1
fi
QT_QPA_PLATFORM=offscreen "$shared_check_build/test_gui_shared" "$@"
