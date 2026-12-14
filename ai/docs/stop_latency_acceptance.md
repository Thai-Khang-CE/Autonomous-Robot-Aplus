# B43–B44: stop latency acceptance

Original thresholds remain unchanged: trigger→confirmed stop ≤ **0,85 s wall monotonic** for both odometry and Gazebo pose; residual translation ≤0,04 m, residual rotation ≤0,03 rad. Odom velocity must be ≤0,003 m/s and ≤0,005 rad/s, Gazebo pose must be stable for **0,20 s simulation time** (at least four samples). Stop is counted at the start of the stable window, after the entire window has been observed. Zero wheel targets or a zero command alone are insufficient for PASS.

| New run | Trigger→watchdog receipt | Trigger→supervisor observation / zero publication | Trigger→odom deceleration | Trigger→Gazebo / odom stop | Mechanism | Result |
|---|---:|---:|---:|---:|---|---|
| Short PPO 0,16 s | 0,004032 s | 0,007432 / 0,008958 s | 0,020212 s | 0,005281 / 0,061692 s | `emergency_stop` event | **PASS** |
| PPO window 0,8 s, retry of FAIL scenario | 0,005190 s | 0,014375 / 0,015919 s | 0,021343 s | 0,023823 / 0,050869 s | `emergency_stop` event | **PASS** |
| Supervisor loss, arc 0,02 m/s + 0,04 rad/s | Event not used | No supervisor | — | 0,292733 / 0,336278 s | watchdog `expired` | **PASS** |
| Bridge loss, same arc | Event not used | No bridge | — | 0,266395 / 0,286100 s | watchdog `expired` | **PASS** |

In the PPO 0,8 s run, event `ppo-bounded_navigation-1052` was triggered at wall 764.962256720; watchdog received it at 764.967447, supervisor observed it at 764.976632058 and published zero at 764.978175316. Odom showed deceleration at sim 9,38; Gazebo pose confirmed stop at sim 9,384, odom at sim 9,4. Gazebo residual: 0,000164 m and 0,000368 rad; final odom 0 m/s, 0 rad/s. No `qualification_boundary` status before or after the event in this run. The robot reduced the distance to the goal by only 0,795 m: **navigation not completed**.

The old FAIL run `ppo_nav1` remains [preserved unchanged](../evidence/controlled_navigation/ppo_nav1.log) and does not count as PASS. SAC 0,8 s run, longer navigation, collision with a contact sensor and formal benchmark are all **NOT RUN**. This result accepts only the stop path at the low envelope, isolated fixture and tested 0,8 s window; it does not yet authorize expanded navigation.

Regression command: `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 timeout 150s python -m pytest -o addopts= -p no:cacheprovider -q ai/tests` → **134 passed in 25.75s**. Build command: `colcon --log-base ... build --packages-select robot_aplus_description robot_aplus_simulation --base-paths src --build-base ... --install-base ... --event-handlers console_direct+` → **2 packages finished**. Each Gazebo probe uses `timeout -k 12s`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, a separate ROS domain/Gazebo partition and a preflight fingerprint matching the binary. [Logs, timeline, CSV and manifest](../evidence/stop_latency/) provide evidence for the figures above.
