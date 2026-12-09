# Observer freshness measurement race — 2026-12-08

A snapshot defect in `ReadinessObserver.freshness_failures()` was reproduced under controlled conditions: the code captured monotonic `now` before reading a callback timestamp that could just have been updated. When the callback runs between these operations, its new timestamp can exceed `now`; the condition `0 <= age <= 0,300` falsely labels very fresh data as stale. This mechanism is confirmed by a test, rather than inferred from low CPU use.

## Evidence

- `baseline_1ms20hz` FAIL zero-only at wall 41712,741817; last clock receipt 41712,740717 and watchdog receipt 41712,740793, both about 1 ms before failure. The error reported stale clock/watchdog, but the CSV contains no corresponding 300 ms gap. This session had no nonzero command and no policy.
- Test `test_callback_update_after_now_cannot_make_recent_data_falsely_stale` deliberately updates the callback between capturing `now` and checking. The old code FAILed with the exact false label; 4 other tests PASSed (`snapshot_red.log`).
- The new code copies callback fields and the TF dictionary before capturing `now`; it checks age against snapshot completion time. Future tolerance, stale limit and epoch validation are unchanged. Tests after correction **5/5 PASS**, including rejection of genuinely stale data, future timestamps and previous epochs (`snapshot_green.log`).
- `snapshot_fixed_1ms20hz` PASS for one zero-only window of **120 wall seconds**, with no automatic re-arm and no threshold change. The native WorldStatistics/resource collector log recorded 0 dropped records.

This snapshot is not claimed to be atomic across all ROS state: each field is copied once and TF is copied separately; this corrects timestamp ordering to avoid reading a future receipt caused by a concurrent callback. Epoch/sensor synchronization checks remain unchanged. Runtime failures retain the snapshot ages used for the decision, avoiding inference from values that changed afterward.

## Limits

Do not apply this observer defect to `sacfull_03`: ROS scan actually had a 348 ms gap and the native observer a 319 ms gap. That run remains FAIL and requires separate simulator/sensor verification. This does not explain or relabel the historical 304,510 ms watchdog or 318,592 ms publish.

Evidence: `ai/evidence/sustained_sensor_health_20261208/`, including source-before, red/green exit codes, zero-only FAIL/PASS, native health/resource traces. Only the fixture and test changed; the supervisor/watchdog/control path is unchanged.
