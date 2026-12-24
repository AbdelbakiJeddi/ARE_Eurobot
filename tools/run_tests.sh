#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

echo "=== Python unit tests ==="
for test_dir in src/*/test; do
  if [ -d "$test_dir" ]; then
    echo "--- $test_dir ---"
    python3 -m unittest discover -s "$test_dir" -p "test_*.py" -v
  fi
done

echo "=== STM32 firmware host tests ==="
bash src/myrobot_hardware/firmware/stm32f407_robot_control/tests/run_tests.sh
