#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
flags=(-std=gnu11 -Wall -Wextra -Werror -Wundef
       -DMOTION_LAB_MAX_DELTA=250 -DMOTION_LAB_MAX_VELOCITY=30
       -Itests/can_authorization/mocks -ICore/Inc)
echo '=== CAN authorization and transmit tests ==='
gcc "${flags[@]}" \
  tests/can_authorization/policy_wrapper.c Core/Src/canopen_sync.c \
  tests/can_authorization/mocks/mock_hal.c \
  tests/can_authorization/mocks/mock_motion.c \
  tests/can_authorization/test_policy.c \
  -o "$work/policy"
"$work/policy"
echo '=== C4 motion preparation and enable tests ==='
gcc "${flags[@]}" -ffunction-sections -fdata-sections -Wl,--gc-sections \
  Core/Src/motion_control.c Core/Src/cia402.c Core/Src/can_driver.c Core/Src/canopen_sync.c \
  tests/can_authorization/mocks/mock_hal.c tests/motion_prepare/test_prepare.c \
  -o "$work/prepare"
"$work/prepare"
echo '=== PDO configuration transaction tests ==='
gcc "${flags[@]}" \
  Core/Src/pdo_mode.c Core/Src/cia402.c \
  tests/can_authorization/mocks/mock_hal.c tests/can_authorization/mocks/mock_motion.c \
  tests/pdo_mode/test_pdo_mode.c -o "$work/pdo"
"$work/pdo"
echo '=== Target-gated SYNC transport tests (isolated bus stub) ==='
gcc "${flags[@]}" Core/Src/canopen_sync.c \
  tests/can_authorization/mocks/mock_hal.c tests/sync_gate/test_sync_gate.c \
  -o "$work/sync_gate"
"$work/sync_gate"
echo '=== UART console receive and cancellation tests ==='
gcc -std=c11 -Wall -Wextra -Werror -Wundef \
  -Itests/console/mocks -ICore/Inc Core/Src/console.c Core/Src/console_reply.c \
  tests/console/test_console.c -o "$work/console"
"$work/console"
echo '=== Console command matching and SYNC dispatch gate tests ==='
gcc -std=c11 -Wall -Wextra -Werror -Wundef -ICore/Inc \
  tests/console/test_registry.c -o "$work/registry"
"$work/registry"
