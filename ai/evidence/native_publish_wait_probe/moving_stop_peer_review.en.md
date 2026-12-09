<!-- English translation; original record unchanged. Source: ai/evidence/native_publish_wait_probe/moving_stop_peer_review.md; SHA256: 9a7dea15955d79e9628e442001488434d82514ec06c12c08d570bbb82b549ee5 -->

# Review of the transition from preflight to a moving-stop test

The Fast DDS UDP loopback configuration results, Gazebo shutdown SIGSEGV and 10/10 strict zero-only sequence were sent to the project chat. Its response is review advice, not independent verification or permission to run.

- **PASS — Zero-only preflight.** Readiness, command ownership, zero-output arm, watchdog and simulator exit were verified in 10/10 sessions with the frozen configuration.
- **NOT RUN — Moving-stop on this configuration.** One deterministic-command trial, without a policy, is required. Demonstrate motion before stop and actual stopping within 0.85 s of the stop request, using both Gazebo pose and odometry. Keep the simulator running for the existing stop-observation window.
- **NOT RUN — SAC/PPO on this configuration.** Review the stop result before policy testing. Recheck command ownership and endpoint matching when the actual worker is introduced.

## Harness comparison

`ai/scripts/qualify_gazebo_stop.py` has an arc test at 0.02 m/s and 0.04 rad/s, a 0.85 s stop threshold and a 0.20 s simulation-time observation window. It starts the supervisor through the old path, and its fingerprint excludes the DDS loopback profile. `ai/scripts/verify_policy_navigation.py` checks the qualified profile and endpoint ownership. Running the old arc command unchanged does not qualify the new configuration.

Before the trial, use the fixture's exact hash/binary/profile; verify process-level DDS loopback, distinguish data sharing from SHM transport, and verify publisher GID/PID and Gazebo endpoints. Freeze speed, acceleration, duration and displacement limits within the approved envelope; verify abort outside the supervisor process before the single arm. Record stop-request, receipt, zero wheel targets, deceleration and confirmed stationary times. At completion, check no reactivation, no watchdog expiration and complete traces after Gazebo exits.

This discussion ran no Gazebo motion, SAC, PPO or benchmark. It changed neither code nor the 10/10 criteria.
