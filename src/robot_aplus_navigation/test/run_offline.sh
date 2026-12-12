#!/usr/bin/env bash
set -euo pipefail
pkg=$(ros2 pkg prefix --share robot_aplus_navigation)
out=$(realpath -m "${1:-planning-evidence}")
mkdir -p "$out"
domain_base="${PLANNING_TEST_DOMAIN:-84}"
if ! [[ "$domain_base" =~ ^[0-9]+$ ]] || (( domain_base < 1 || domain_base > 93 )); then
    echo "ERROR: PLANNING_TEST_DOMAIN must be an integer in [1, 93] (8 suites need base..base+7 <= 100); got '$domain_base'" >&2
    exit 2
fi
export ROS_DOMAIN_ID="$domain_base"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
planner=""

stop() {
    if [[ -n "$planner" ]]; then
        kill -INT -- "-$planner" 2>/dev/null || true
        for _ in $(seq 1 25); do
            kill -0 "$planner" 2>/dev/null || break
            sleep 0.2
        done
        if kill -0 "$planner" 2>/dev/null; then
            kill -TERM -- "-$planner" 2>/dev/null || true
            for _ in $(seq 1 15); do
                kill -0 "$planner" 2>/dev/null || break
                sleep 0.2
            done
        fi
        if kill -0 "$planner" 2>/dev/null; then
            kill -KILL -- "-$planner" 2>/dev/null || true
        fi
        wait "$planner" 2>/dev/null || true
        planner=""
    fi
}

assert_launch_alive() {
    local log="$1"
    sleep 0.5
    if ! kill -0 "$planner" 2>/dev/null; then
        echo "ERROR: global_planning.launch.py exited prematurely; see $log" >&2
        tail -n 30 "$log" >&2 || true
        exit 1
    fi
}

trap stop EXIT
base_domain=$ROS_DOMAIN_ID
for suite in indoor routes passages open obstacle disconnected maze; do
    export ROS_DOMAIN_ID=$((base_domain++))
    map="$pkg/maps/fixtures/$suite.yaml"
    if [[ "$suite" = indoor ]]; then map="$pkg/maps/aplus_indoor.yaml"; fi
    setsid env --default-signal=INT ros2 launch robot_aplus_navigation global_planning.launch.py offline_test:=true map:="$map" >"$out/$suite-launch.log" 2>&1 &
    planner=$!
    assert_launch_alive "$out/$suite-launch.log"
    python3 "$pkg/test/benchmark.py" "$suite" "$out" | tee "$out/$suite.log"
    stop
done
# Controlled G3 repeat on the same map with a short inflation radius.
export ROS_DOMAIN_ID=$base_domain
mkdir -p "$out/short-inflation"
python3 - "$pkg/config/nav2_params.yaml" "$out/short-inflation/params.yaml" <<'PYCFG'
import sys, yaml
from pathlib import Path
p = yaml.safe_load(Path(sys.argv[1]).read_text())
p['global_costmap']['global_costmap']['ros__parameters']['inflation_layer']['inflation_radius'] = 0.20
Path(sys.argv[2]).write_text(yaml.safe_dump(p))
PYCFG
setsid env --default-signal=INT ros2 launch robot_aplus_navigation global_planning.launch.py offline_test:=true \
    map:="$pkg/maps/fixtures/routes.yaml" params_file:="$out/short-inflation/params.yaml" \
    >"$out/short-inflation/launch.log" 2>&1 &
planner=$!
assert_launch_alive "$out/short-inflation/launch.log"
python3 "$pkg/test/benchmark.py" routes "$out/short-inflation" --probe-clearance | tee "$out/short-inflation/routes.log"
