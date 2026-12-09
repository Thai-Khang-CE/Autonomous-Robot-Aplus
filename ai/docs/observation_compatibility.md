# A02 — Observation compatibility between 2D and LaserScan

`ScanPreprocessor` receives a pure Python representation of LaserScan, a planar pose and a goal already expressed in the same frame. Both the adapter and `Navigation2DEnv` share the formulas in `navigation_contract.py`. Retain the current training configuration in `ai/configs/environment.yaml`.

| Component | Applied rule |
|---|---|
| Elements 0–7 | Eight directions 0°, 45° … 315° CCW relative to the robot body, starting from the front. Select the nearest ray by circular angle; if two rays tie or the two seam endpoints share a direction, use the shorter range. Clip range at 3,5 m then divide by 3,5 m. |
| Element 8 | Euclidean goal distance divided by the 2D world diagonal `6√2`, clipped at 1. |
| Elements 9–10 | Sin then cos of the goal bearing relative to pose yaw, using the existing geometry function. |
| Type and bounds | ndarray shape `(11,)`, float32. Range and goal distance in [0,1]. Sin/cos in [−1,1]. |

Scan angles are calculated from `angle_min + i × angle_increment`, after adding mounting yaw. Both increasing and decreasing scan directions are supported. Full-circle coverage with sufficient resolution for eight directions is required. If `angle_max` is present, cross-check against the last ray. The scan frame must match the declared mounting. Pose and goal must share a frame. The caller is responsible for TF at the correct time and the pose of the correct robot body. Xacro currently places the LiDAR at the same XY origin as `base_link`. Mounts with XY offset are rejected because they change occlusion; pure yaw rotation is supported.

Any NaN, −Inf or range outside the declared limits invalidates the snapshot. +Inf is also rejected by default. Enable the convention that +Inf means no-return only after verifying the producer. When enabled, convert +Inf to `range_max` before normalization. Do not take the minimum over an entire sector for the policy because that can change the distribution of the eight individual 2D rays. A separate collision guard considers all beams.

## Evidence

- A unit test creates a 2D scene and pose with obstacles, generates a 360-ray scan and compares all 11 elements with the output of `Navigation2DEnv` with absolute error 1e−7. Other cases check reversed scans, yaw mount, seam, invalid data and mismatched frames.
- 800 2D steps with 5 reset seeds [0–4], action RNG seed 22, 160 steps per seed. The stream hash comprising observation bytes, reward, terminal/truncation and pose matches between main and feature. Both runs have 12 resets after terminal. SHA-256 `1d5b435fdd1d82cf1547ad72216d6467628f3e3159b84c50d276843e7e515e4e`. [Test scope](integration_readiness_report.md)
- Replay of a 360-sample Gazebo scan produces a valid observation and both checkpoints can predict. Pose and goal are simulated in the replay. [Input details and results](policy_runtime_verification.md)

Remaining differences include an angular step of approximately 1°, scan-plane height, near range 0,08 m, 3D collisions and obstacle geometry/shape. Distribution equivalence or the impact on success/collision in Gazebo has not been verified. If the mount has XY offset or the scan lacks coverage, retain fail-safe behavior until a separately verified mapping design is available.
