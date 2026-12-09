# B21 — LaserScan verification in Gazebo

Tested on Ubuntu WSL2, ROS Jazzy and Gazebo Harmonic 8.15.0. The test uses real scans while stationary. [Acceptance report](gazebo_safety_acceptance.md)

## No-return convention

The worker and supervisor have the ROS parameter `laser_inf_is_no_return`, default **false**. Enable it only for a verified LaserScan source. When enabled, the adapter converts **only** `+Inf` to `range_max`, then selects eight rays and normalizes using the 3,5 m clip used during training. The supervisor applies the same convention when checking clearance across the full scan. No change to the 11D observation space or checkpoint.

NaN, −Inf, finite values outside [range_min, range_max], incorrect frame and scans with insufficient coverage are still rejected. Without scan/pose or TF, no forwarding occurs. Old sensor stamps, old receipt age, non-advancing clock and scan–odom skew are still checked independently. Finite values closer than the clearance threshold still trigger a stop, even if the remaining rays are `+Inf`. Unit test cases check these branches with the parameter enabled.

At the ROS layer, odom sometimes arrives before TF with the same timestamp. The snapshot retains at most eight odom samples and selects the latest sample with TF at **its exact** timestamp, without waiting for TF. Age and skew are still evaluated using the original timestamp/receipt. Tests confirm use of the correct older sample paired with TF when the latest sample has no transform yet.

## Live results

| Environment | Expected | Measured |
|---|---|---|
| Empty `baseline.sdf` | No surface in the scan plane, 360 no-return | **PASS** · 360/360 `+Inf`. The adapter rejects by default. The profile with no-return enabled yields eight values of 1,0 and guard minimum 10,0 m. |
| `motion_safety_fixture.sdf` | Four inner wall surfaces at 1,1 m from origin, scan of 360 rays with finite returns | **PASS** · 360/360 finite. The ray near the forward direction at 0,008751 rad measured 1,100067 m, expected 1,100042 m. |
| Full fixture scan | Theoretical range `1,1/max(|cos θ|,|sin θ|)`, accepted max error 0,025 m | **PASS** · MAE 0,001605 m, largest error 0,005791 m. |

The front wall has centre X=1,2 m, thickness 0,2 m and height 0,6 m, intersecting the LiDAR plane at nominal height 0,190 m. The test does not establish safety with other scan sources or low objects outside the LiDAR plane.

The main command is `timeout -k 12s 50s python ai/scripts/qualify_gazebo_stop.py --phase empty_scan --output …` and phase `preflight`. Both exited 0. Logs at `~/robot_aplus_ws/motion_safety_evidence/{verified_empty_scan,final_preflight}.log`.
