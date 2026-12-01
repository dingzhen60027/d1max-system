#!/usr/bin/env bash
# Build and run Qt worker tests with the in-process fake SDK. No robot connection.
set -euo pipefail
test_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
sdk_default='/home/dndx/d1max/platform/sdk/highlevel_sdk_v0.1.0_charging_v2/ubuntu22.04/RobotSDK-0.1.0-charging_v2-x86_64'
sdk_include="${ROBOT_SDK_INCLUDE:-${D1MAX_SDK_ROOT:-$sdk_default}/include}"
if [[ ! -f "$sdk_include/robot_sdk/sdk_client.hpp" ]]; then
  printf '%s\n' 'Set ROBOT_SDK_INCLUDE to the official SDK include directory.' >&2
  exit 1
fi
gui_check_build="$(mktemp -d -t d1manual-qt-checks.XXXXXXXX)"
cleanup(){
  rm -f -- "$gui_check_build/moc_remote_gui_backend.cpp" "$gui_check_build/test_gui_backend.moc" "$gui_check_build/test_gui_backend" "$gui_check_build/moc_remote_window.cpp" "$gui_check_build/test_gui_window" "$gui_check_build/test_gui_workflow"
  rmdir -- "$gui_check_build"
}
trap cleanup EXIT
moc "$test_root/src/remote_gui_backend.hpp" -o "$gui_check_build/moc_remote_gui_backend.cpp"
moc "$test_root/tests/test_gui_backend.cpp" -o "$gui_check_build/test_gui_backend.moc"
read -r -a qt_flags <<<"$(pkg-config --cflags --libs Qt5Core Qt5Test)"
"${CXX:-g++}" -std=c++17 -O1 -Wall -Wextra -Wno-unused-parameter -Wno-unused-function \
  -pthread -fPIC -I"$sdk_include" -I"$gui_check_build" \
  "$test_root/tests/test_gui_backend.cpp" "$test_root/src/remote_gui_backend.cpp" \
  "$gui_check_build/moc_remote_gui_backend.cpp" "$test_root/tests/test_fake_sdk.cpp" \
  -Wl,--wrap=open "${qt_flags[@]}" -o "$gui_check_build/test_gui_backend"
dependencies="$(ldd "$gui_check_build/test_gui_backend")"
if [[ "${dependencies,,}" == *robot_sdk* || "${dependencies,,}" == *robotsdk* ]]; then
  printf 'Refusing test executable linked to a vendor SDK:\n%s\n' "$dependencies" >&2
  exit 1
fi
QT_QPA_PLATFORM=offscreen "$gui_check_build/test_gui_backend" "$@"
moc "$test_root/src/remote_window.hpp" -o "$gui_check_build/moc_remote_window.cpp"
read -r -a widget_flags <<<"$(pkg-config --cflags --libs Qt5Widgets Qt5Test)"
"${CXX:-g++}" -std=c++17 -O1 -Wall -Wextra -Wpedantic -fPIC \
  "$test_root/src/remote_window.cpp" "$gui_check_build/moc_remote_window.cpp" \
  "$test_root/tests/test_gui_window.cpp" "${widget_flags[@]}" -o "$gui_check_build/test_gui_window"
QT_QPA_PLATFORM=offscreen "$gui_check_build/test_gui_window"
"${CXX:-g++}" -std=c++17 -O1 -Wall -Wextra -Wno-unused-parameter -Wno-unused-function \
  -pthread -fPIC -I"$sdk_include" \
  "$test_root/tests/test_gui_workflow.cpp" "$test_root/src/remote_window.cpp" \
  "$test_root/src/remote_gui_backend.cpp" "$gui_check_build/moc_remote_window.cpp" \
  "$gui_check_build/moc_remote_gui_backend.cpp" "$test_root/tests/test_fake_sdk.cpp" \
  -Wl,--wrap=open "${widget_flags[@]}" -o "$gui_check_build/test_gui_workflow"
workflow_dependencies="$(ldd "$gui_check_build/test_gui_workflow")"
if [[ "${workflow_dependencies,,}" == *robot_sdk* || "${workflow_dependencies,,}" == *robotsdk* ]]; then
  printf 'Refusing GUI workflow linked to a vendor SDK:\n%s\n' "$workflow_dependencies" >&2
  exit 1
fi
QT_QPA_PLATFORM=offscreen "$gui_check_build/test_gui_workflow"
