#!/usr/bin/env bash
# Build only in the workspace build tree. Never modify the stock ROS installation.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
here=$(cd "$(dirname "$0")" && pwd)
base=${1:?absolute build directory}
mkdir -p "$base"
cd "$base"
g++ -std=c++17 -O2 -I/opt/ros/jazzy/include -I/opt/ros/jazzy/include/rcutils "$here/replay.cpp" \
    -L/opt/ros/jazzy/lib -lnav2_navfn_planner -lrcutils -o replay
LD_LIBRARY_PATH="/opt/ros/jazzy/lib:$LD_LIBRARY_PATH" ldd replay | grep 'libnav2_navfn_planner.so => /opt/ros/jazzy/lib/'
if [[ "$2" == replay ]]; then exit 0; fi

mkdir -p src/nav2_navfn_planner
cd src/nav2_navfn_planner
while read -r hash path; do
    mkdir -p "$(dirname "$path")"
    if [[ "$path" == src/navfn.cpp && -f ../navfn.orig ]]; then
        cp ../navfn.orig "$path"
    fi
    if ! echo "$hash  $path" | sha256sum --check --status 2>/dev/null; then
        curl -fsSL --retry 3 "https://raw.githubusercontent.com/ros-navigation/navigation2/1.3.14/nav2_navfn_planner/$path" -o "$path"
    fi
done < "$here/upstream.sha256"
sha256sum -c "$here/upstream.sha256"
cp src/navfn.cpp ../navfn.orig
python3 "$here/instrument.py" src/navfn.cpp
diff -u ../navfn.orig src/navfn.cpp > "$base/counter.diff" || test $? -eq 1
cd "$base"
colcon build --packages-select nav2_navfn_planner --allow-overriding nav2_navfn_planner --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
