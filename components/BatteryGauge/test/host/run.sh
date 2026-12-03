#!/usr/bin/env bash
# Build and run the BatteryGauge checks on the host (macOS or Linux), with sanitizers.
# The gauge is plain C++, but the checks also read the chair's battery_curve from
# MIBconfig.hpp, which pulls in the Arbiter and so espp's headers (run `idf.py reconfigure`,
# or any build, in the repo root once to fetch them) and the rammp-rtps submodule's
# BatteryState constants. driver/gpio.h is a stub.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
component="$here/../.."
components="$component/.."
managed="${MANAGED_COMPONENTS:-$components/../managed_components}"
if [ ! -d "$managed/espp__logger" ]; then
  echo "espp headers not found in $managed; run 'idf.py reconfigure' in the repo root" >&2
  exit 1
fi
out="${OUT_DIR:-$(mktemp -d)}"
# ASan deadlocks at startup under Apple clang on recent macOS, so it runs on Linux only.
sanitizers=undefined
if [ "$(uname)" = Linux ]; then sanitizers=address,undefined; fi
c++ -std=c++20 -Wall -Wextra -Werror -g -fsanitize="$sanitizers" \
  -I "$component/include" \
  -I "$components/MIBConfig/include" \
  -I "$components/Arbiter/include" \
  -I "$components/DifferentialDrive/include" \
  -I "$components/../external/rammp-rtps/components/rammp_rtps_messages/include" \
  -I "$here/stub" \
  -I "$managed/espp__base_component/include" \
  -I "$managed/espp__logger/include" \
  -I "$managed/espp__format/include" \
  -isystem "$managed/espp__format/detail/fmt/include" \
  "$here/main.cpp" -o "$out/battery_gauge_host_test"
"$out/battery_gauge_host_test"
