# Gazebo navigation and benchmark reproducibility

The stacked changes start from the team main branch. The worlds change contains
Gazebo scenes and occupancy maps. The simulator runtime change contains ROS 2
launch, model and bridge configuration, watchdog and stop helpers. The Python
change integrates policy inference, command supervision, scenario generation,
benchmark validation, attempt ledgers, ingestion and offline analysis.

## Installation and checks

Build the two maintained ROS packages in an isolated Ubuntu 24.04 ROS Jazzy
workspace with Gazebo Harmonic. Source the new install before running ROS tests.

```sh
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --packages-select robot_aplus_description robot_aplus_simulation
source install/local_setup.bash
PYTHONPATH="$PWD/ai/src:${PYTHONPATH:-}" python -m pytest ai/tests
make format-check
```

The generation inputs for selected static navigation scenes include the existing
maps, SDFs and scenario manifests. The dynamic demo generator reproduces the
separate demonstration scenes. It does not alter the held-out roster.
Certain historical runtime profiles used pinned Nav2 lifecycle and ROS–Gazebo
bridge overlays. Those dependency sources and their licenses are preserved in
the historical integration branch. Do not substitute a stock dependency for a
pinned profile where the existing loader checks require an exact identity.

## Experimental provenance and limitations

The Runtime V5 YAMLs and historical route receipt preserve the prior 300-case
protocol. They carry historical approval fields and local checkpoint references.
They do not authorize a fresh held-out execution on this checkout. The separate
299-case PPO/SAC review is the prospective design. Its output and supporting
receipt remain review-only until the matching runtime is qualified and frozen.
The four preserved historical result records anchor the known exposure of
`open-held_out_test-00-00`. They do not replace the full evidence trace for
outcome revalidation.

Archived checkpoints and raw simulator traces remain in the original workspace.
Checkpoint paths must be bound to separately retained bytes and checked against
recorded SHA-256 digests. The clean branch changes the source identity even
where equivalent implementation bytes are carried over. Rebuild and bind a
fresh exact runtime before qualification or freeze. The stamped command profile
is experimental and currently limited to zero-only verification. Historical
successes and failures retain the scope and source identity of their runs.

The report sources are maintained in the separate academic report repository.
The original PR #5 branch preserves its historical commits and existing GitHub
discussion. Local runtime logs, research trace directories, checkpoint archives,
build trees and debugging artifacts remain outside the replacement source stack.
