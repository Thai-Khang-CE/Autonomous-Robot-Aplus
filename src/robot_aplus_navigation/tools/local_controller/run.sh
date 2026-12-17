#!/bin/bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source install/setup.bash
exec python3 -u "$(dirname "$0")/benchmark.py" "$@"
