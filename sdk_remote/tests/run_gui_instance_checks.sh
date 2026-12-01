#!/usr/bin/env bash
# Exercise same-user GUI instance IPC using offscreen QWidget child processes.
# No SDK headers, vendor libraries, robot objects, or robot connection are used.
set -euo pipefail
test_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
instance_check_build="$(mktemp -d -t d1manual-instance-checks.XXXXXXXX)"
cleanup() {
  rm -f -- "$instance_check_build/test_gui_instance"
  rmdir -- "$instance_check_build"
}
trap cleanup EXIT
read -r -a qt_flags <<<"$(pkg-config --cflags --libs Qt5Widgets Qt5Network)"
"${CXX:-g++}" -std=c++17 -O1 -Wall -Wextra -Wpedantic -fPIC \
  "$test_root/tests/test_gui_instance.cpp" "${qt_flags[@]}" \
  -o "$instance_check_build/test_gui_instance"
dependencies="$(ldd "$instance_check_build/test_gui_instance")"
if [[ "${dependencies,,}" == *robot_sdk* || "${dependencies,,}" == *robotsdk* ]]; then
  printf 'Refusing test executable linked to a vendor SDK:\n%s\n' "$dependencies" >&2
  exit 1
fi
QT_QPA_PLATFORM=offscreen "$instance_check_build/test_gui_instance" "$@"
