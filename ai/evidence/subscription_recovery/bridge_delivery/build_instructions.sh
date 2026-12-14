# Invoke with an unused directory path to reproduce the source overlay.
set -eo pipefail
evidence=$(cd "$(dirname "$0")" && pwd)
target=${1:?supply a new directory}
test ! -e "$target"
git clone --branch 1.0.25 --depth 1 https://github.com/gazebosim/ros_gz.git "$target"
cd "$target"
test "$(git rev-parse HEAD)" = b87d7523400a695a10d47ca7b8cb5fa86d5b8d9d
git apply "$evidence/bridge_source_final.patch"
cp "$evidence/delivery_trace.hpp" ros_gz_bridge/src/
source /opt/ros/jazzy/setup.bash
export PATH=/usr/local/bin:/usr/bin:/bin:/opt/ros/jazzy/bin
CMAKE_BUILD_PARALLEL_LEVEL=3 MAKEFLAGS=-j3 timeout 900 colcon build --base-paths ros_gz_bridge --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release '-DCMAKE_CXX_FLAGS_RELEASE=-O1 -DNDEBUG'
