# Stage C-SIM runtime contract amendment 4.1

**Date:** 2026-12-09
**Status:** user-authorized working protocol; official capstone acceptance criteria remain unverified.

## Decision

The runtime_v4 working configuration had three inconsistent assumptions, so the pre-held-out working freeze is amended before the new C1 episode set. No held-out C2 episode has been run under the previous values. This amendment does not change watchdog, emergency-stop, geometry, goal, timeout, or robot limits.

- Policy caps are set to **0.07 m/s and 0.15 rad/s**, matching `policy_manifest.runtime_v4.yaml`, the protocol, and `qualification_summary.json`. Values above these caps remain unqualified. The earlier 0.02/0.04 m/s/rad/s values remain the lower caps used by the 0.8-second SAC smoke; they were not the highest qualified envelope.
- The runtime LiDAR profile is set to **30 Hz** across the runtime contract, policy manifest, and protocol. The fresh zero-only and bounded SAC smoke evidence both used 30 Hz. This is a working profile supported by those specific runs, not a claim that 30 Hz is universally optimal or an official project requirement. A 40 Hz candidate remains rejected after a simulator stall; older 20 Hz evidence is retained and is not rewritten.
- Nav2 AMCL `update_min_d`/`update_min_a` are set to **0.02 m / 0.04 rad**, matching the tested AMCL candidate and supporting the localization freshness bound. The prior runtime_v4 values 0.25 m / 0.2 rad are recorded as superseded configuration values.

## Evidence basis

- `ai/evidence/controlled_motion_envelope_20261208/qualification_summary.json` records the qualified policy caps.
- `ai/evidence/amcl_assisted_navigation_20261209/zero_only_localization_fix_30hz_01/` records current-epoch AMCL readiness, explicit zero-only arm, 117 final zero commands, 22/22 watchdog receive/refresh records and no watchdog expiry.
- `ai/evidence/amcl_assisted_navigation_20261209/sac08_after_localization_fix_02/` records 30 Hz, existing SAC checkpoint identity, bounded nonzero policy movement, and measured stops below 0.85 s. It is a smoke test, not goal completion.
- `ai/configs/stage_c/nav2_params.amcl_candidate.yaml` has SHA-256 `d7c4148128d1c6b491b32549a7cac5d9739293b4617ea451243bbd4a078cfbd3` and the matching AMCL motion thresholds.

## Freeze controls

The scenario manifest and held-out IDs are unchanged. The protocol manifest SHA remains `24b3ec5d4216f184e37fac9fbecd631d06c49a850cd2738f5a7e0d6d6591a16b`; the protocol version is advanced from draft.4 to draft.5. New validation results must record the amended config hashes and source identity. Validation outcomes remain excluded from the held-out test metric.
