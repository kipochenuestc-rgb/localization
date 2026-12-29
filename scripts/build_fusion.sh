#!/usr/bin/env bash
set -eo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
rev=2fffc570a25d0df172720bac034fbdb6a13d2162
if [[ ! -f /.dockerenv ]]; then
    src=${FASTLIO_SOURCE:-$root/runs/fastlio_src}
    if [[ ! -d "$src/.git" ]]; then
        git clone --no-checkout https://github.com/Ericsii/FAST_LIO_ROS2.git "$src"
        git -C "$src" checkout --detach "$rev"
        git -C "$src" submodule update --init --recursive
    fi
    [[ $(git -C "$src" rev-parse HEAD) == "$rev" ]]
    [[ $(git -C "$src/include/ikd-Tree" rev-parse HEAD) == e2e3f4e9d3b95a9e66b1ba83dc98d4a05ed8a3c4 ]]
    exec docker run --rm -v "$root:/repo:ro" -v "$src:/upstream:ro" -v localization-cpp-humble:/ws -w /ws --entrypoint bash "${FUSION_IMAGE:-adtoolbox/autoware-humble:local}" /repo/scripts/build_fusion.sh
fi
source /opt/ros/humble/setup.bash
cd /ws
mkdir -p src/{ndt_localization,fast_lio}
cp /repo/src/ndt_localization/* src/ndt_localization/
sed -i 's/\r$//' src/ndt_localization/*.{cpp,hpp}
(cd src/ndt_localization && patch --batch -p1 < /repo/patches/humble.patch)
cp -r /upstream/{CMakeLists.txt,package.xml,include,msg,src,launch,config,rviz} src/fast_lio/
sed -i 's/\r$//' src/fast_lio/{CMakeLists.txt,package.xml,src/*.{cpp,h,hpp}}
(cd src/fast_lio && patch --batch -p1 < /repo/patches/fastlio.patch)
cp /repo/src/fusion/fastlio_*.hpp src/fast_lio/src/
MAKEFLAGS=-j2 colcon build --packages-select fast_lio ndt_localization --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS_RELEASE=-O2
bash /repo/scripts/compile_fusion.sh
