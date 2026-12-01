#!/usr/bin/env bash
# Only a loopback HTTP fixture; no ROS, vendor SDK or production API.
set -euo pipefail
test_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
entry_check_build="$(mktemp -d -t d1manual-navigation-entry.XXXXXXXX)"
cleanup(){ find "$entry_check_build" -maxdepth 1 -type f -delete; rmdir -- "$entry_check_build"; }
trap cleanup EXIT
moc "$test_root/tests/test_navigation_entry.cpp" -o "$entry_check_build/test_navigation_entry.moc"
read -r -a qt_flags <<<"$(pkg-config --cflags --libs Qt5Network Qt5Test)"
"${CXX:-g++}" -std=c++17 -O1 -Wall -Wextra -fPIC -I"$entry_check_build" \
  "$test_root/tests/test_navigation_entry.cpp" "${qt_flags[@]}" -o "$entry_check_build/test_navigation_entry"
"$entry_check_build/test_navigation_entry" "$@"
