#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
gcc -std=gnu11 -Wall -Wextra -DCAN_TX_LEVEL=CAN_TX_LEVEL_MOTION \
  -Itests/can_authorization/mocks -ICore/Inc \
  tests/can_authorization/policy_wrapper.c \
  tests/can_authorization/mocks/mock_hal.c \
  tests/can_authorization/mocks/mock_motion.c \
  tests/can_authorization/test_policy.c \
  -o /tmp/gantry_motion_policy_tests
/tmp/gantry_motion_policy_tests
