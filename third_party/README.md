# Dependency source modified during integration

These are copies of the source inputs used by the two locally qualified overlays. They are not build binaries or modifications to the installed ROS distribution.

- ros_gz_bridge 1.0.25: command-path tracing/diagnostic bridge. Original local source: `~/robot_aplus_ws/bridge_diagnostic/ros_gz_bridge`.
- nav2_lifecycle_manager 1.3.14: lifecycle/shutdown fix from the qualified overlay. Original local source is under `verification_artifacts/stage_c_nav2_lifecycle_fix_20261207_01/src/`.
- source_manifest.json records each file's SHA256; files were compared byte-for-byte against the local inputs. Apache 2.0 LICENSE text and copyright headers are retained.

Build the main robot packages with `colcon build --base-paths src`. To reproduce the dependency overlay, build it separately using colcon with `--base-paths third_party/ros_gz_bridge third_party/nav2_lifecycle_manager --cmake-args -DBUILD_TESTING=OFF`, after sourcing ROS 2 Jazzy and the dependencies declared in package.xml.

Binary hashes can differ with the toolchain or build path. Requalify actual loader/clock/zero-only/safety behavior on the target environment and update the qualification evidence appropriately; do not disable the runtime dependency guard to pass a gate. Publishing source to the remote repository does not establish Stage C acceptance.
