#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
cd "$(mktemp -d)"
cp -r /ws/src/fast_lio .
file=fast_lio/src/laserMapping.cpp
test "$(grep -Fc 'auto P = kf.get_P();' "$file")" = 1
sed -i '/auto P = kf.get_P();/r /repo/tests/zero_pose.inc' "$file"
MAKEFLAGS=-j2 colcon build --packages-select fast_lio --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS_RELEASE=-O2
cp build/fast_lio/fastlio_mapping /experiment/zero_mapping
sed 's|^lio=/ws/.*|lio=/experiment/zero_mapping|' /repo/scripts/run_fusion.sh > /experiment/replay.sh
