#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
cc -std=c11 -Wall -Wextra -Werror -Wundef -DMOTION_LAB_MAX_DELTA=250 \
   -ICore/Inc Core/Src/csp.c tests/csp_generator/test_csp.c -o "$work/csp"
"$work/csp"
cc -std=c11 -Wall -Wextra -Werror -Wundef -DMOTION_LAB_MAX_DELTA=250 \
   -ICore/Inc Core/Src/csp.c tests/csp_generator/test_csp_run.c -o "$work/csp_run"
"$work/csp_run"
cc -std=c11 -Wall -Wextra -Werror -Wundef -ICore/Inc \
   Core/Src/timing_log.c tests/timing_log/test_timing_log.c -o "$work/timing_log"
"$work/timing_log"
cc -std=c11 -Wall -Wextra -Werror -Wundef -ICore/Inc \
   Core/Src/csp_exchange.c tests/csp_generator/test_csp_exchange.c -o "$work/csp_exchange"
"$work/csp_exchange"
cc -std=c11 -Wall -Wextra -Werror -Wundef -DMOTION_LAB_MAX_DELTA=250 \
   -Itests/can_authorization/mocks -ICore/Inc Core/Src/csp_production.c \
   Core/Src/csp.c Core/Src/csp_exchange.c Core/Src/canopen_sync.c Core/Src/timing_log.c \
   tests/csp_production/test_production.c -o "$work/csp_production"
"$work/csp_production"
