#!/usr/bin/env bash
# Build and run the seat math checks with the project geometry on the host.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
component="$here/../.."
kinematics="$component/../SeatKinematics"
out="$(mktemp -d)"
trap 'rm -rf "$out"' EXIT
c++ -std=c++20 -Wall -Wextra -Wshadow -Werror \
  -I "$component/include" -I "$kinematics/include" -I "$kinematics/test" \
  -I "$component/../MIBConfig/include" \
  "$here/main.cpp" "$component/src/seat_leg_map.cpp" "$kinematics/src/seat_kinematics.cpp" \
  -o "$out/seat_control_host_test"
"$out/seat_control_host_test"
