#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
if [[ -d /opt/autoware/autoware_adapi_v1_msgs ]]; then
    source /opt/autoware/autoware_adapi_v1_msgs/share/autoware_adapi_v1_msgs/package.bash
fi
cmake -S /repo/src/fusion -B /ws/fusion -DCMAKE_BUILD_TYPE=Release
cmake --build /ws/fusion -j2
ctest --test-dir /ws/fusion --output-on-failure
