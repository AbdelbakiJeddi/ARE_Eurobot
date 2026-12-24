#!/usr/bin/env bash
# Build and run host tests for the hardware-free control code.
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p build
gcc -std=c11 -Wall -Wextra -Werror -O1 -fsingle-precision-constant \
    -I../Core/Inc ../Core/Src/robot.c ../Core/Src/pid_v1.c test_robot.c \
    -lm -o build/test_robot
./build/test_robot
