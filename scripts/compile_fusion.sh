#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
cmake -S /repo/src/fusion -B /ws/fusion -DCMAKE_BUILD_TYPE=Release
cmake --build /ws/fusion -j2
ctest --test-dir /ws/fusion --output-on-failure
