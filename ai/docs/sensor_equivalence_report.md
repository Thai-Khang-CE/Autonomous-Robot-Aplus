# B02 — 2D sensor and LaserScan comparison

Stage A retains an 11-element observation ordered as eight CCW rays starting at angle 0°, normalized goal distance, then sin/cos of the bearing. B0 compares three range calculations: the exact eight rays of the 2D environment, the LaserScan ray nearest in angle, and the minimum over a ±22,5° region around each direction. Every measured range is clipped to 3,5 m before computing MAE over the eight elements. Observation error equals the error in metres divided by 3,5.

## Results

| Scenario | Nearest ray versus 2D MAE / max (m) | Region minimum versus 2D MAE / max (m) | Nearest ray versus region minimum MAE / max (m) |
|---|---:|---:|---:|
| Empty room, robot at the centre | 0,000022 / 0,000115 | 0,124209 / 0,251350 | 0,124188 / 0,251350 |
| Robot rotating beside a wall | 0,009319 / 0,044982 | 0,342966 / 1,290729 | 0,351970 / 1,335712 |
| Obstacle between two policy directions | 0,003893 / 0,018748 | 0,540739 / 2,361929 | 0,543085 / 2,361929 |
| Low object below the scan plane | 0,341393 / 2,700000 | 0,582998 / 2,700000 | 0,247844 / 0,669343 |
| Incorrect origin assumption, X offset 0,15 m | 0,073928 / 0,215081 | 0,239447 / 0,943070 | 0,275872 / 0,943070 |
| Recorded Gazebo indoor scan | NOT RUN | NOT RUN | 0,559483 / 1,269811 |

The first five cases are synthetic. The low-object case removes that object from the scan-plane model to measure its effect, without simulating Gazebo ray tracing. The 0,15 m offset case feeds an origin-offset scan through the processor as if it were concentric to quantify the error from ignoring extrinsics. The actual runtime rejects mounts with XY translation. The indoor scan at 4,0 s contains all 360 rays. Odom was recorded separately at 4,98 s and there is no matching 2D ray-cast scene. The 0,559483 m error is the difference between the two methods on the same scan, equivalent to MAE 0,159852 in the observation.

## Geometry and choices

- Expanded Xacro confirms that `base_footprint → base_link` is (0,0,0,065) m and `base_link → lidar_link` is (0,0,0,125) m, both with zero RPY. The LiDAR plane is 0,190 m above the nominal footprint. XY is concentric in the current model. The numerical environment casts rays from the disc centre, with no height. Low objects may be absent from the scan despite being within the collision region.
- The scan has angular range [−π,+π] including both endpoints, with a step of approximately 1,0028°. The maximum quantization deviation measured at the eight directions is 0,501391° for the recorded scan. The adapter uses metadata angles and handles the seam and reversed scans. Near range 0,08 m and far range 10 m according to Xacro. The eight elements still use 3,5 m normalization. Goal uses `6√2`, then sin/cos.
- Retain the nearest ray for the policy to stay close to the 2D distribution. The supervisor checks the minimum over the entire scan so it can stop for obstacles between policy rays. This still does not resolve occlusion, objects outside the scan plane or navigation performance. Timestamp-synchronized scan/odom/TF pairs and matching geometry are needed to measure live differences.

## Reproduction and evidence

```bash
python ai/scripts/compare_sensor_models.py \
  --scan "$HOME/robot_aplus_ws/setup-logs/scan-indoor-default.yaml"
xacro src/robot_aplus_description/urdf/mobile_robot.urdf.xacro
```

Both measurements completed with exit 0. Original scan SHA-256 `6986a3d3702d7cc1b1728346d3928087a97ce4cf5a2639cae203561d599ec521`. JSON and expanded URDF are in `~/robot_aplus_ws/stage_b0_evidence/`. Gazebo was not rerun to generate new data.
