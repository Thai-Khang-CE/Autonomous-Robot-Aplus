# B51–B52: clock synchronization analysis

Initial HEAD e08c157, branch feat/gazebo-policy-adapter. Changes to .gitattributes, three B45–B50 reports and ai/evidence/controlled_policy_navigation/sac_080/worker.log were preserved. The preceding SAC run FAILed before arm with invalid_clock then clock_rewound; it emitted no command different from 0 and did not move. Raw clock was not captured then, so historical publisher PIDs cannot be traced.

Architecture: simulation.launch.py runs Gazebo and a one-way bridge from /world/aplus/clock to ROS /clock; robot_state_publisher and bridge use use_sim_time=true. Worker and supervisor use monotonic clocks for safety expiry and subscribe to ROS clock to evaluate sensor stamps. Before correction, the worker started before Gazebo; the rewind fault latched permanently. The SAC Gazebo log warned of an additional /clock publisher, unlike the single-source fixture log.

| Fixture | Sources | Observation |
|---|---|---|
| single_source2 | 1 ROS publisher; 6.606 samples | 0 backward jumps |
| duplicate_monitored | maximum 2 ROS and 2 Gazebo publishers; 6.779 ROS samples | 239 ROS backward jumps; epoch 243; after stopping the second launch, count returned to 1 |
| reset_clean | 1 ROS and 1 Gazebo publisher; 20.683 ROS samples | Gazebo world clock went from 1.501 to 0.0 s; epoch 1; ROS clock delivered no backward sample |

Each raw sample has monotonic receipt time and simulation time. gazebo_clock_fields.csv separately records Gazebo sim, real, system; topology.json records ROS endpoints and Gazebo publisher counts; events.json records launch, stop and reset requests. Differences are calculated only within the same clock domain. Gazebo topic_info element 0 is the publisher, verified with gz topic -i; the first tool version mistakenly recorded subscribers, was retained outside the repository for traceability and is not used for conclusions.

**Evidence-backed conclusion:** two Gazebo processes sharing a partition create multiple clock sources and backward jumps, consistent with the SAC warning. Because SAC lacks raw topology, the PID causing the historical fault cannot be confirmed. Reset is an independent cause: the ROS bridge may not forward a 0 sample observable by the subscriber, while Gazebo clock rewinds. The Python WorldControl request timed out after 3 s, but raw world clock proves reset occurred afterward; a timeout does not prove reset failed.

Raw sources and checksums: ../evidence/clock_recovery/. Original SAC FAIL: ../evidence/controlled_policy_navigation/. No motion test.
