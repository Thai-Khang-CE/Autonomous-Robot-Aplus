# Stage C scope inventory

## Current update — 2026-12-07

The user requested continuing until Stage C-SIM is complete, finalizing the working protocol and authorizing Gazebo after each safety gate. B1b has limited technical PASS for the fixture and bounded motion; completed navigation has not been demonstrated. The Stage C benchmark has not started. Working protocol: 90 validation and 300 held-out (30/100 per category), the same scenario IDs for Nav2/PPO/SAC; the official acceptance specification outside the repo remains unverified. Gazebo only, no real hardware. Sections below record the inventory and decisions at the initial time; they must not be interpreted as the latest status.


## Decision update 2026-12-07

The user requested finalizing the protocol and completing Stage C-SIM. The current working configuration is [experiment_protocol.yaml](../configs/stage_c/experiment_protocol.yaml); Gazebo motion is authorized subject to safety gates. B1b only has limited PASS on the fixture; PPO/SAC have not reached the goal. The external official acceptance specification remains UNKNOWN. Older status statements below are retained to preserve history and do not supersede the new configuration.

Inspection date: 2026-12-06.

## Current status

The user provided the **Stage C-SIM — Gazebo Navigation Benchmark & Optimization** handoff on 2026-12-06. This handoff describes research questions and **proposed** criteria, explicitly stating that formal approval has not been demonstrated. Thus an intended technical scope is now available for offline preparation; the **official acceptance spec remains unverified**.

- B1b has **limited technical PASS** on an isolated fixture and short motion windows according to the [completion review](policy_integration_completion_review.md). PPO/SAC did not complete navigation to the goal.
- Stage C-SIM motion benchmark: **NOT STARTED** at this update. Gazebo motion is user-authorized after each safety gate; real hardware is not authorized.
- The current working protocol is 300 held-out tests (100/category), 90 validation (30/category), and an 80% overall point estimate with Wilson 95% CI. This is not the official acceptance spec.
- Offline metric and protocol preparation can continue. Drafts are in [Stage C protocol](navigation_protocol/README.md); they must not be used to self-authorize motion.

The inventory below records the repository/handoff source search before the user provided Stage C context. It no longer means “there is no Stage C description at all”; it only shows that an official specification was not found in the sources inspected at that time.


## Search results

- Searched all Markdown in repository `~/robot_aplus_ws/repo`: no Stage C heading, C01–Cxx checklist or “Stage C” scope description was found.
- Searched the handoff workspace open at `C:\Users\Viet.Nguyen.Van\viet\RL`: `TASK_CHECKLIST.md` exists, but it is the AI Integration Readiness T01–T26 checklist, describing initial audit/setup/plan, without Stage C. The handoff's `CODEX_START_HERE.md` also requires stopping at readiness without implementation; this is not the current Stage C definition.
- B1b reports describe B31–B92 and policy/safety gates but do not mention Stage C.

## Decision at the initial inventory time (historical)

When the initial inventory was written, Stage C was recorded as **BLOCKED / scope unavailable; NOT RUN** because no Stage C handoff was available. That status was updated by the user's 2026-12-06 context above. The new context still does not confirm official task IDs, approver or acceptance thresholds.


## Additional read-only remote inspection

Existing remote-tracking refs (origin/main, two Week 10/AI branches) and the origin/main ai/docs path were inspected; no Stage C checklist was found. ai/docs/integration_contract.md on origin/main explicitly states draft/NOT implemented and describes the interface/Week 11 Nav2 baseline without assigning Stage C task IDs or acceptance criteria. The repository's GitHub issue list returned empty. No fetch/checkout/main changes, no push/merge.

Still missing to open Stage C: official instructions/checklist with task IDs, acceptance criteria, safety limits and deliverables.

## Discussion in ChatGPT project RL

A question about the original checklist was sent to the Read Conversation Memory conversation on 2026-12-06. The response stated that a Stage C specification with source, version and task ID had not been recovered. This is information from the conversation, not verified on Jira. Source: https://chatgpt.com/g/g-p-6b14fc51f730819187aa82f239978d04-rl/c/6b14fc93-3544-83ec-9b03-8a4f6b76165a

ChatGPT proposed six preparation tasks for the project owner to review.

| Proposed item | Reviewable result |
|---|---|
| P1. Find the specification | Source, version, scope, responsible person and acceptance criteria. Record UNKNOWN for missing fields. |
| P2. Reconcile B1b blockers | Each result links to the original run and a PASS, FAIL or NOT RUN decision. |
| P3. Check clock and feedback | Fixture for odom/clock ordering, stale data, epoch and TF. |
| P4. Trace candidate to final command | Identify acceptance or rejection points using actual data, explicitly recording intervals where messages cannot be joined. |
| P5. Reconcile watchdog and shutdown | Cite traces, verifiable mechanisms and limits for each run. |
| P6. Prepare the review record | Manifest, hashes, reproduction commands, evidence matrix and open risks. |

P1–P6 are proposals. Official task IDs, Stage C scope and acceptance criteria remain UNKNOWN. Current B1b figures come from outcomes.json of batch prearm_cooperative_server_stop.


## Update after Gazebo UDP loopback validation

[Current B1b evidence](loopback_motion_acceptance.md) records PASS for preflight, stop pulses and two SAC/PPO sessions of up to 0,8 seconds. Both policies moved toward the goal without reaching it. The official acceptance scope for all B1b and starting the Stage C benchmark still require comparison with project criteria.

The 2026-12-06 handoff added a technical proposal for the Gazebo benchmark, including Nav2/PPO/SAC, open/indoor/narrow categories, held-out scenarios and SR, CR, TR, SPL metrics. The 150-scenario proposal and C-ENTRY criteria are marked as drafts. The official version has not been verified. The Stage C benchmark remains NOT RUN.

The [Stage C-SIM checklist](navigation_benchmark_checklist.md) was handed over as a proposal. Searching for Robot Aplus in the existing Jira/Confluence connection returned no specification. The [latest B1b decision](policy_integration_completion_review.md) keeps the motion gate BLOCKED due to a new expiry before arm.



<!-- STAGE_C_C4_ASSESSMENT_2026_12_09 -->


## Experimental status update — 2026-12-09

Stage C-SIM has immutable held-out plan v9, but the benchmark is incomplete: PPO/SAC each have one successful episode on the same open layout; the Nav2 attempt was safety-aborted due to a stale zero command. C3 has only descriptive analysis. The C4 assessment was prepared with a NO-GO decision; Stage C is not claimed complete or release-ready. The formal acceptance spec remains unverified. See the [C3 report](navigation_results_analysis_2026-12-09.md) and [C4 report](simulation_release_assessment_2026-12-09.md).
