#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p build
FLAGS="-std=c11 -Wall -Wextra -Werror -O1 -fsingle-precision-constant -I../Core/Inc"
CONTROL="../Core/Src/robot.c ../Core/Src/pid_v1.c"
gcc $FLAGS $CONTROL test_robot.c -lm -o build/test_robot
gcc $FLAGS $CONTROL ../Core/Src/tuning.c test_tuning.c -lm -o build/test_tuning
./build/test_robot
./build/test_tuning
