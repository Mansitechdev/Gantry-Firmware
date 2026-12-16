#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")/.."

work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

for p in 10 5 2 1; do
    echo "===== PERIOD ${p} ms ====="

    flags=(
        -Wall -Wextra -Werror -Wundef
        -DMOTION_LAB_MAX_DELTA=250
        -DMOTION_LAB_MAX_VELOCITY=30
        -DCSP_CYCLE_PERIOD_MS="${p}U"
        -Itests/can_authorization/mocks
        -ICore/Inc
    )

    gcc -std=gnu11 "${flags[@]}" \
        Core/Src/canopen_sync.c \
        tests/can_authorization/mocks/mock_hal.c \
        tests/sync_gate/test_sync_gate.c \
        -o "$work/sync_gate_$p"

    "$work/sync_gate_$p"

    gcc -std=c11 "${flags[@]}" \
        Core/Src/csp_production.c \
        Core/Src/csp.c \
        Core/Src/csp_exchange.c \
        Core/Src/canopen_sync.c \
        Core/Src/timing_log.c \
        tests/csp_production/test_production.c \
        -o "$work/production_$p"

    "$work/production_$p"


    gcc -std=gnu11 "${flags[@]}" \
        Core/Src/pdo_mode.c \
        Core/Src/cia402.c \
        tests/can_authorization/mocks/mock_hal.c \
        tests/can_authorization/mocks/mock_motion.c \
        tests/pdo_mode/test_pdo_mode.c \
        -o "$work/pdo_$p"

    "$work/pdo_$p"

    echo "PERIOD ${p} ms: PASS"
done

echo "ALL PERIOD TESTS PASSED"
