<!-- English translation; original record unchanged. Source: ai/evidence/navigation_policy_pilots_20261208/phase_audit_correction.md; SHA256: 0106f3954ba0fc3c357e3cbfe32f633ef734029c58e39af818f40e880e5dbb60 -->

# Correct phase-specific age aggregation without changing safety limits

`ppo5_02` passed runtime, but the old audit FAILED at a global source age of 323.568 ms. The stale samples preceded supervisor creation. The existing startup contract records these gaps separately, with no publisher/arm, and requires restarting the full 2 s freshness period. The old audit applied the same threshold to uncontrolled startup, contrary to the phase separation designed and tested before this run.

The corrected audit preserves the global maximum and every old FAIL. Using monotonic time and the same boot, it verifies that all pre-supervisor statuses are awaiting_command/zero_only with zero wheel targets. From the supervisor's first runtime_source_provenance event onward, both receipt age and readiness-source age must be <=300 ms. Later samples are not exempt, including stop/cleanup. All other arm/owner/deadline/trace/stopping checks remain unchanged. Motion is not rerun to change a label. The separate offline audit rerun is saved to a new file, `independent_phase_aware_audit.json`; `ppo5.v2.outcome.json` and the old AssertionError log remain FAIL.

The underlying startup-gap origin and historical watchdog 304.510 ms / publish 318.592 ms causes remain UNRESOLVED.
