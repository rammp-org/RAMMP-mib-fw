#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../../../.."
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
for mode in default flatbot measured; do
  flags=(-std=c++20 -Wall -Wextra -Werror)
  case "$mode" in
    flatbot) flags+=(-DMIB_ROBOT_FLATBOT) ;;
    measured) flags+=(-DMIB_SEAT_TF) ;;
  esac
  c++ "${flags[@]}" -Icomponents/MibSystem/include -Icomponents/SeatKinematics/include -Icomponents/SeatControl/include \
    -Icomponents/MIBConfig/include -Iexternal/rammp-rtps/components/rammp_rtps_messages/include \
    components/MibSystem/test/host/seat_tf.cpp -o "$out/$mode"
  "$out/$mode"
done
