# Stage C runtime snapshot — 2026-12-08

**PASS**: 390 scenarios and 39 worlds were reverified against the model under qualification. `scenario_manifest.runtime_v4.yaml` preserves every ID, split, category, world/map hash, seed and start/goal from v3. No held-out runs or tuning. All routes remain feasible; no route length changed.

Current model source hash: `25c00179e6e4920c7f004ab4c02c02f11444e38c6e3927e7f6fc450064a638ff`. V3 is preserved. The v3 hash includes Xacro simulation/safety plugins and is outdated; the matching old model source could not be reconstructed, so physical equivalence to the v3 hash is **UNVERIFIED**, not inferred from comments or filenames.

Source hash is separated from the canonical collision/inertial/joint XML hash. Expanded URDF, canonical physical model and runtime contract snapshots are retained in `ai/evidence/stage_c_runtime_freeze_20261208/` and `ai/configs/stage_c/runtime_contract.v4.yaml`.

The 0,34 × 0,24 m collision body has circumscribed radius 0,20808652 m. Planning radius is rounded up to 0,209 m, retaining 0,05 m margin and 0,10 m grid. Physical geometry is unchanged. The actual reference algorithm is 8-connected Dijkstra with diagonal corner cutting prohibited; the previous A-star label was corrected. This is a grid reference path, not an exact continuous-space shortest path. SPL must be labeled grid-reference SPL with this limitation.

The working protocol changed draft.3 → draft.4 only to reference new manifest/model metadata; 300 held-out, 90 validation, 0,25 m goal, 1 s hold, 120 simulation-second timeout and all safety limits are unchanged. Formal capstone acceptance remains unverified; the user authorized the Gazebo working protocol.

The first freeze **FAILed statically** because the script assumed link name `lower_deck_link`; the actual model places deck collisions in `base_link`. No ROS/motion started. Script v2 checks actual collision dimensions and PASSed; the FAIL log remains in `freeze.log`, PASS in `freeze.v2.log` and `freeze_verification.json`.

Nav2 configuration still needs a consistent radius snapshot before Nav2 qualification; this freeze alone does not complete C0/Stage C.
