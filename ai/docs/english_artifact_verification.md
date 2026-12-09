# English artifact verification — 2026-12-09

The current repository documentation is English. User conversation remains Vietnamese. This is a language migration, not a new simulation qualification.

## Scope and provenance

- 118 current documents were translated or reviewed, preserving measured results, uncertainty and historical decisions.
- 43 historical reports have full English companions, indexed in [English evidence index](evidence_english_index.md).
- All 51 inventoried original evidence records remain byte-for-byte unchanged: 43 reports and 8 recorded source patches.
- Proper names, existing link identifiers and two quoted historical Python input strings retain their original spelling. These are data identifiers, not untranslated narrative.
- The runtime source, tests, configurations and safety thresholds are unchanged from source checkpoint 23b455f2cda56dbb5af3b0d41439ee2444e6f4e3. This migration does not modify Overleaf or checkpoints.

## Verification

| Check | Result |
|---|---|
| Current documents and companion prose screened with the full Vietnamese character set | PASS; no remaining untranslated prose found |
| Original evidence SHA256 comparison | PASS; 51/51 unchanged |
| Independent comparison of five high-risk reports | PASS after six semantic corrections and remaining ASCII-word corrections; original findings retained |
| Numbers, code literals, links and chronological scope | Reviewed against original backups; formatting-only advisory differences retained explicitly |
| New safety or navigation experiment | NOT RUN for this migration |
| Runtime behavior change | None |
| Underlying historical runtime root causes | Not reclassified by translation |

The independent review caught omitted no-retry statements, reversed FAIL-preservation wording, a changed Stop-reuse subject and altered authorization/timing descriptions. These translations were corrected in current documents and matching companions. The original review and resolution/recheck remain available under the evidence directory.

Numeric-screening advisories include decimal comma versus decimal point, leading zeroes, English range punctuation, dates and punctuation adjoining a number in the original. They are not treated as proof of changed measurements. A missing decision index 159 was restored. Existing link-fragment compatibility is retained through an anchor where a heading was translated.

## Evidence and reproducibility

Evidence directory: `ai/evidence/english_artifact_migration_20261209/`. It contains the inventory, bounded translation assignments, completion checks, immutable-record coverage, independent semantic findings/recheck and final language verification. Current-document originals are also retained in Git at the source checkpoint and in the byte-exact external backup:

`/home/nvviet05/robot_aplus_ws/verification_artifacts/english_artifact_migration_20261209/originals/`

Checks performed for this change are the language/provenance verifier, Python compilation of its helpers, scoped and complete `git diff --check`, and staged-scope review. The prior 824-test regression and two-package build remain results for the unchanged runtime source; they are not presented as newly executed tests for translated prose.

C4 remains NO-GO. Translation neither completes the remaining navigation work nor resolves the historical 304.510 ms watchdog expiration, 318.592 ms publish interval or original subscription RuntimeError.
