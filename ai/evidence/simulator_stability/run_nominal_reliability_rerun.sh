#!/usr/bin/env bash
# no nounset: ROS setup scripts read optional variables
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/simulator_stability_evidence/install/setup.bash
export PYTHONPATH="$PWD/ai/src:$PWD/ai/scripts:$PYTHONPATH"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export QT_QPA_PLATFORM=offscreen
export LIBGL_ALWAYS_SOFTWARE=1
base=/home/nvviet05/robot_aplus_ws/simulator_stability_evidence
printf 'mode,iteration,domain,exit_code,output\n' > "$base/nominal_rerun_outcomes.csv"
for mode in all time_only; do
  for iteration in $(seq 1 10); do
    if [ "$mode" = all ]; then domain=$((190+iteration)); else domain=$((200+iteration)); fi
    export ROS_DOMAIN_ID="$domain"
    export GZ_PARTITION="robot_aplus_qualification_nominal_rerun_${mode}_${iteration}"
    output="$base/nominal_rerun_${mode}_${iteration}"
    echo "START mode=$mode iteration=$iteration domain=$domain wall=$(date --iso-8601=seconds)"
    timeout -k 6s 80s /home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/bin/python \
      ai/scripts/verify_clock_rearm.py --output "$output" --reset-mode "$mode" \
      > "$base/nominal_rerun_${mode}_${iteration}_run.log" 2>&1
    status=$?
    printf '%s,%s,%s,%s,%s\n' "$mode" "$iteration" "$domain" "$status" "$output" >> "$base/nominal_rerun_outcomes.csv"
    echo "END mode=$mode iteration=$iteration status=$status wall=$(date --iso-8601=seconds)"
    if [ "$status" -ne 0 ]; then
      echo "STOP safety failure; preserve evidence"
      exit "$status"
    fi
  done
done
