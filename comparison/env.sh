# Source from the root of a dedicated checkout after activating the Python venv.
source /opt/ros/jazzy/setup.bash || return 1
source install/local_setup.bash || return 1
source comparison/local/lifecycle/local_setup.bash || return 1
source comparison/local/amcl/local_setup.bash || return 1
export PYTHONPATH="$PWD/ai/src:$PWD/ai/scripts:$PYTHONPATH"
export ROBOT_APLUS_SOURCE_DEADLINE_NS=140000000
