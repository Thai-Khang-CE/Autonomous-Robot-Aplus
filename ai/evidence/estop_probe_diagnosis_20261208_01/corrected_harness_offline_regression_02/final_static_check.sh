#!/usr/bin/env bash
cd /home/nvviet05/robot_aplus_ws/repo
RUN=ai/evidence/estop_probe_diagnosis_20261208_01/corrected_harness_offline_regression_02
/usr/bin/python3 -m py_compile ai/src/robot_aplus_rl/bounded_motion.py ai/tests/test_bounded_motion.py ai/scripts/verify_stage_c_navigation_prearm.py ai/evidence/estop_probe_diagnosis_20261208_01/native_arm_ppo_bounded_08s_01/offline_stop_reanalysis.py > "$RUN/post_report_py_compile.log" 2>&1
printf '%s\n' "$?" > "$RUN/post_report_py_compile_exit_code.txt"
git diff --check > "$RUN/post_report_diff_check.log" 2>&1
printf '%s\n' "$?" > "$RUN/post_report_diff_check_exit_code.txt"
python3 - "$RUN" <<'PY'
from pathlib import Path
import sys
root=Path("/home/nvviet05/robot_aplus_ws/repo")
run=Path(sys.argv[1])
paths=[
 "ai/src/robot_aplus_rl/bounded_motion.py",
 "ai/tests/test_bounded_motion.py",
 "ai/scripts/verify_stage_c_navigation_prearm.py",
 "ai/docs/b1b_ppo_bounded_stop_harness_correction_2026-12-08.md",
 "ai/evidence/estop_probe_diagnosis_20261208_01/native_arm_ppo_bounded_08s_01/offline_stop_reanalysis.py",
]
bad=[]
for relative in paths:
    for number,line in enumerate((root/relative).read_text(encoding="utf-8").splitlines(),1):
        if line.endswith((" ","\t")):
            bad.append(f"{relative}:{number}")
(run/"post_report_untracked_whitespace.txt").write_text(
 "PASS\n" if not bad else "FAIL\n"+"\n".join(bad)+"\n",encoding="utf-8")
sys.exit(bool(bad))
PY
printf '%s\n' "$?" > "$RUN/post_report_untracked_whitespace_exit_code.txt"
