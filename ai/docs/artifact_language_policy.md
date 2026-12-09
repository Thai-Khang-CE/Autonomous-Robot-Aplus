# Artifact language policy

User-facing conversation is Vietnamese. Code, comments, current documentation, decisions and human-readable evidence reports are English.

Existing raw measurements, logs, binary traces and recorded source inputs remain immutable. English historical-report companions are indexed in [English evidence index](evidence_english_index.md). Translations do not rerun tests, relabel FAIL, establish new PASS results or change any safety threshold.

Names of people, existing URI/link identifiers and verbatim historical input strings are data, not untranslated narrative. Preserve them when translation would break identity, navigation or reproduction. The active runtime source was already English; this migration does not change robot-control behavior.

Current-document originals are preserved in Git history and a byte-exact local backup under the English artifact migration verification directory. Each translated report is checked against its original for measured values, commands, identifiers, links, status labels and historical certainty. A Unicode scan is only a screening aid, not proof of translation accuracy.

The Overleaf report, checkpoints, historical failures and original raw evidence remain untouched. Future experiment summaries must be written directly in English.
