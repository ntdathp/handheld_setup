#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
tests="$root/src/livox_flir_sync_ros2/livox_flir_sync/firmware/tests"
standalone="$root/src/mid360_flir_clock.ino"
if [[ ! -f "$standalone" ]]; then
  standalone="$root/src/mid360_flir_clock/mid360_flir_clock.ino"
fi
cmp "$standalone" "$tests/../mid360_flir_clock/mid360_flir_clock.ino"
work="$(mktemp -d /tmp/mid360-firmware-test.XXXXXX)"
trap 'rm -rf -- "$work"' EXIT
g++ -std=c++17 -Wall -Wextra -Werror -I "$tests/stubs" "$tests/firmware_logic_test.cpp" -o "$work/firmware_test"
"$work/firmware_test"
