# B26–B28: pause/resume and re-arm timing

## Clocks and thresholds

The probe records Python monotonic wall-clock and watchdog steady-clock on the same WSL machine; Gazebo CSV records both wall and simulation time. Odometry uses the DiffDrive simulation stamp and monotonic receipt time. The first odometry sample after resume may span the interval before pause. Therefore pause duration is bounded between the last record with stationary sim time and the first record with advancing sim time.

B1a+ thresholds **unchanged**: from fault request until odometry and pose are stably stopped ≤ **0,85 s wall**; translational velocity ≤ **0,003 m/s** for ≥ **0,20 s simulation time**; post-fault displacement ≤ **0,04 m**. Active wall time after subtracting pause and simulation time are only for causal analysis, not substitutes for the 0,85 s comparison.

## Causes of historical FAIL results

The B1a+ run in the external-to-repo directory motion_safety_evidence/pause_resume_verified: watchdog latched at wall **9104,226169 s**, sim **8,897 s**. Sim time remained stationary until at least **9105,299605 s** and had advanced at **9105,320255 s**: pause duration **1,073436–1,094086 s**. Odometry stabilized at **9105,350605 s**. Latch to stability **1,124436 s > 0,85 s (FAIL)**; active wall time after latch only **0,030350–0,050999 s**. The first odometry sample after resume was 0,0175 m/s but crossed the pause boundary; the next sample ~2,24×10⁻¹² m/s. Pose changed by at most 0,023 mm after latch.

Ruby CLI run [run4](../evidence/safety_gate/pause_resume_run4.log): fault to latch **1,289260 s**, pause **0,876612–0,897708 s**, total fault to stable odometry **2,240305 s (FAIL)**. Active wall time after subtracting pause remained **1,342597–1,363693 s**; CLI startup overhead was the second cause. Raw JSON from the old harness printed pass=true despite pause_wall_deadline_met=false: this is a labeling error, **the correct conclusion is FAIL**. The harness now prints pass=false and exits nonzero if thresholds are not met.

## Fix and rerun

The probe uses the existing Gazebo Transport Python binding for arm, pause/resume and e-stop. The external abort process remains independent. Candidates are monotonic-stamped before inference; the supervisor rejects candidates older than 0,3 s, before arm, or older than the previous one. A one-way bridge brings watchdog status back to ROS; pause, errors or status older than 0,3 s all disarm and set /cmd_vel to zero. ROS arm requires an exclusive route, fresh downstream zero_only, valid scan/odom/TF/clock. The first tick after arm requires scan and odom received **after arm**; candidates must also be created after arm. The watchdog only accepts a separate arm with fresh zero; after pause it latches until a new simulator session.

| Final run | Pre-fault odom / Gazebo speed | Pause wall | Fault → stable odom wall | Active wall minus pause | Sim latch → stable odom | Post-fault distance Gazebo / odom | Result |
|---|---:|---:|---:|---:|---:|---:|---|
| [status](../evidence/safety_gate/pause_resume_status.log) | 0,02346 / 0,02293 m/s | 0,108997–0,130519 s | **0,220777 s** | 0,090258–0,111780 s | 0,028 s | 0,350 / 0,296 mm | **PASS** |
| [final](../evidence/safety_gate/pause_resume_final.log) | 0,02298 / 0,02486 m/s | 0,094450–0,114706 s | **0,211633 s** | 0,096927–0,117183 s | 0,037 s | 0,181 / 0,567 mm | **PASS** |

Both runs had zero wheel targets after latch; maximum pose deviation after latch **0,023 mm**. The final run replayed an old candidate after resume. [Command CSV](../evidence/safety_gate/pause_resume_final/supervisor_commands.csv) records **0 nonzero ROS commands after resume**; supervisor logs record downstream_stop. Odometry after resume near zero; observation continued for **0,34 s simulation time**. The two new PASS runs do not erase historical FAIL results.

## Commands and limitations

In WSL, source ROS Jazzy and overlay safety_gate_evidence/install; set ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST, a separate ROS_DOMAIN_ID and GZ_PARTITION per run, PYTHONPATH pointing to ai/src. Command: timeout -k 12s 65s python ai/scripts/qualify_gazebo_stop.py --phase pause_resume --output DIR --preflight approved_fixture.json. The final two runs exit 0. Raw CSV/log and checksums in [evidence](../evidence/safety_gate/).

**NOT RUN:** pause while turning, clock reset, jitter/other machine loads, PPO/SAC and hardware. This is only a measurement in the fixture at the stated speeds.
