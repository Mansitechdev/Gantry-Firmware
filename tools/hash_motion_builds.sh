#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
for conf in Motion_lab_X Motion_lab_XZ; do
  if [[ ! -s "$conf/Timer_Test.elf" ]]; then
    echo "ERROR: $conf/Timer_Test.elf missing. Build BOTH configs in STM32CubeIDE first." >&2
    exit 1
  fi
done
sha256sum Motion_lab_X/Timer_Test.elf Motion_lab_XZ/Timer_Test.elf | tee MOTION_BUILD_SHA256SUMS.txt
echo 'Checksums are for build identification ONLY, not safety certification.'
