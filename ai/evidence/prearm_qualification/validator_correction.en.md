<!-- English translation; original record unchanged. Source: ai/evidence/prearm_qualification/validator_correction.md; SHA256: 6ea44032cc88522a8ce165da0ab8f2515fba419163a6fa896c78ef5c74f50e07 -->

# Validator correction before continuing the sequence

The run_01 harness exited 0. Validator v1 FAILED because it required missing_command on the first timer after explicit arm. This was a new test condition, not the existing CommandSafetySupervisor._feedback_fault behavior. Source requires scan/odom.received_at > armed_at, so stale_feedback during ticks waiting for post-arm samples is expected fail-closed behavior. Raw run_01 records stale_feedback at 1.705, 44.877 and 95.611 ms, then missing_command at 147.621 ms, within the 300 ms freshness age.

The supervisor source, threshold, clock, bridge, world, observation window and run command are unchanged. Validator v2 permits an initial post-arm wait of at most 300 ms, matching existing ControlLimits.max_sample_age, then requires continuous missing_command for the rest of the window. Every watchdog fault still FAILS. Later stale_feedback is not treated as normal.

validator_v1.py, outcomes_validator_v1.json, runs_validator_v1.csv, frozen_manifest_validator_v1.json and run_01/validation_error.log preserve the old validator FAIL. Validation v2 on the same raw evidence is saved separately. Integration run_01 is not rerun. Every run in the sequence will use validator v2. The manifest revision records only the validator change; all other source/binary/config must match. Run_02 onward uses the same source/binary and run_01 parameters, without a test or arm retry.

## Reassessment result

Validator v2 still FAILS trace completeness: launch.log lacks watchdog_trace_summary dropped=0 and Gazebo process finished cleanly. The sequence does not continue. Runs 2–10 remain NOT RUN. The proposed v2 plan above was not executed. The classifier correction does not make run_01 PASS.
