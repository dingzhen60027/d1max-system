#!/usr/bin/env bash
# Real Qt client + production protocol/core, fake vendor receipts only.
set -euo pipefail
test_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
vendor_root='/home/dndx/d1max/platform'
sdk_include="${ROBOT_SDK_INCLUDE:-$vendor_root/sdk/highlevel_sdk_v0.1.0_charging_v2/ubuntu22.04/RobotSDK-0.1.0-charging_v2-x86_64/include}"
monitor_include="${D1MAX_MONITOR_SOURCE:-$vendor_root/d1max_ros2/sdk_bridge_ws/src/d1max_sdk_bridge/src}"
protocol_build="$(mktemp -d -t d1manual-production-protocol.XXXXXXXX)"
cleanup(){ find "$protocol_build" -maxdepth 1 -type f -delete; rmdir -- "$protocol_build"; }
trap cleanup EXIT
for source in remote_gui_backend remote_gui_controller remote_window; do
  moc "$test_root/src/$source.hpp" -o "$protocol_build/moc_$source.cpp"
done
moc "$test_root/tests/test_gui_production_protocol.cpp" -o "$protocol_build/test_gui_production_protocol.moc"
read -r -a qt_flags <<<"$(pkg-config --cflags --libs Qt5Widgets Qt5Network Qt5Test)"
"${CXX:-g++}" -std=c++17 -O1 -Wall -Wextra -Wno-unused-parameter -Wno-unused-function \
  -pthread -fPIC -I"$sdk_include" -I"$monitor_include" -I"$protocol_build" \
  "$test_root/tests/test_gui_production_protocol.cpp" "$test_root/src/remote_gui_controller.cpp" \
  "$test_root/src/remote_gui_backend.cpp" "$test_root/src/remote_window.cpp" \
  "$protocol_build/moc_remote_gui_controller.cpp" "$protocol_build/moc_remote_gui_backend.cpp" \
  "$protocol_build/moc_remote_window.cpp" "$test_root/tests/test_fake_sdk.cpp" \
  -Wl,--wrap=open "${qt_flags[@]}" -o "$protocol_build/test_gui_production_protocol"
dependencies="$(ldd "$protocol_build/test_gui_production_protocol")"
if [[ "${dependencies,,}" == *robot_sdk* || "${dependencies,,}" == *robotsdk* ]]; then
  printf 'Refusing protocol test linked to vendor SDK:\n%s\n' "$dependencies" >&2; exit 1
fi
QT_QPA_PLATFORM=offscreen "$protocol_build/test_gui_production_protocol" "$@"
