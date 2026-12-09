# Command-path startup readiness

Gate 1 BLOCKED after strict_1. Evidence is in ai/evidence/startup_readiness. The historical watchdog failure of 304,510 ms remains UNRESOLVED.

## Distinguishing startup milestones

The bridge_delivery/strict trace has subscription creation at monotonic 1092,825236893 s. The supervisor completed its first publish at 1097,330818993 s. The bridge's first ROS callback began at 1098,481510139 s. The first Gazebo Publish returned at 1098,481637400 s. The watchdog recorded the first command_receive at 1098,483028866 s and lease_refresh at 1098,483217264 s. The processes share boot ID ea28c212-0d30-44cc-b9fd-3ed571f00fdf.

There were 24 completed publishes before the first ROS callback. Subscription creation occurred before the supervisor. The actual DDS endpoint matching time is absent from the trace. The bridge source SubscriberQoS uses KeepLast and default reliability when YAML does not declare separate QoS. The supervisor publishes with depth 1, and the bridge ROS subscription uses the default reliable/volatile configuration, compatible in reliability/durability. Snapshot counts do not suffice to prove matching at the first publish. There is no evidence to attribute those 24 publishes to a specific DDS mechanism.

The current topics are ROS /cmd_vel geometry_msgs/msg/Twist and Gazebo /model/robot_aplus/cmd_vel gz.msgs.Twist. The bridge is one-way ROS_TO_GZ. The arm policy also requires one final owner and one candidate publisher. Previously, arm already required zero_only received within 300 ms together with valid clock/sensor/TF. However, status age was calculated from the ROS callback.

## Demonstrated and corrected readiness error

The before_fix.log test demonstrates that zero_only status with wall=9.6 received by the callback at wall=10.0 still allowed arm. This is stale-source status considered fresh because of the receipt clock. The fix reads the wall value emitted by the watchdog, requires exactly one finite value through an age-range check, after the epoch start time and no older than 300 ms. Future timestamps, NaN, missing timestamps, duplicate timestamps, and pre-epoch timestamps are all rejected. epoch_started_at is updated when inputs invalidate the epoch. Arm uses the time after the snapshot to assess freshness.

Changes are in command_supervisor.py, ros_policy_inputs.py, and ros_command_supervisor.py. Neither watchdog nor bridge was changed in this session. Six new tests check delayed status and malformed/old-epoch status. 155 pytest PASS. The new tests expose a separate readiness error. It does not explain the cause of the historical watchdog expiration.

The watchdog wall uses steady_clock and the supervisor uses monotonic on the same WSL kernel. Clock comparability and boot ID were verified in this session's raw traces. The constraint applies only to the simulation configuration on this same boot. Status currently carries neither a boot ID nor a global epoch ID. Epoch marking relies on the supervisor's invalidation reference. End-to-end reset/re-arm with the fix has not run because the first strict run already FAIL.

## Actual test

verify_policy_navigation.py has a --verify-zero-arm option dedicated to the preflight phase. It creates a candidate endpoint but publishes no candidate. After checking clock/scan/odom/TF through the supervisor, the harness sends exactly one manual arm request and saves explicit_arm.json. There is no arm retry loop. Downstream qualification is not armed in this test, and wheel targets remain zero.

strict_1 had watchdog expired before arm at age 300,506 ms. The arm request at wall 1521,167461197 was rejected by the supervisor because downstream was expired. Clock epoch 0, clock publishers 1, clock_pending false, has_inputs true, has_tf true. The sequence stopped immediately at run 1. There is no valid-arm PASS in Gazebo for the fix yet.

## Limitations

The diagnostic bridge overlay retains the nominal YAML configuration and Twist semantics. Qualification currently has evidence only on this overlay. The average cost of the six bridge milestones was 1,56–3,41 µs in the old microbenchmark. There is no full-pipeline overhead control comparison in the new FAIL session. No historical cause is inferred from logger cost.

## CPU and wall-time diagnostic cycle

See runtime_latency_analysis.md and ai/evidence/runtime_latency. The wording about the bridge in the old startup failure has been corrected. 365,655 ms is the interval between callback entries; the following callback took only 0,111 ms. The new cycle has two instrumentation fixtures and one strict zero-only PASS, with explicit arm accepted using fresh source status approximately 23,464 ms old. Maximum strict lease age was 206,277 ms. 155 pytest and two ROS builds PASS on the current code. The old runtime cause and historical expiration of 304,510 ms remain UNRESOLVED. Gate 1 BLOCKED for motion and the separate 10-run sequence NOT RUN. No runtime correction has been applied.


## Qualification and lifecycle update

The new zero-only attempt at ai/evidence/prearm_qualification_finalized stopped at run_02: run_01 fully PASS, run_02 FAIL lifecycle/evidence, run_03–10 NOT RUN. Maximum lease age run_01 114,420 ms, run_02 140,857 ms, no expiration recorded; no nonzero. Run_02 launch return 2, orphan Gazebo, and missing watchdog summary leave Gate 1 BLOCKED. This is not classified as a watchdog failure in the armed window. Historical expiration 304,510 ms and publish latency 318,592 ms remain UNRESOLVED. See evidence_finalization_verification.md. After the failure, the cleanup helper was corrected offline to wait for the entire active process group; 161 pytest and two ROS builds PASS, py_compile/diff check PASS. No integration rerun after the fix, no commit or motion.
