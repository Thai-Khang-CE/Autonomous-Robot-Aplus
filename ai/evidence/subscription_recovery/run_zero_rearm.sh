#!/usr/bin/env bash
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/simulator_stability_evidence/install/setup.bash
export PYTHONPATH="$PWD/ai/src:$PWD/ai/scripts:$PYTHONPATH"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export QT_QPA_PLATFORM=offscreen LIBGL_ALWAYS_SOFTWARE=1
base=/home/nvviet05/robot_aplus_ws/subscription_recovery_evidence
test ! -e "$base/rearm_outcomes.csv" || exit 99
printf 'iteration,mode,domain,exit_code,output\n' > "$base/rearm_outcomes.csv"
for iteration in $(seq 1 10); do
  if [ $((iteration%2)) -eq 1 ]; then mode=all; else mode=time_only; fi
  domain=$((140+iteration))
  export ROS_DOMAIN_ID="$domain"
  export GZ_PARTITION="robot_aplus_qualification_b81_rearm_${iteration}"
  output="$base/rearm_${iteration}"
  log="$base/rearm_${iteration}_run.log"
  test ! -e "$output" && test ! -e "$log" || exit 98
  echo "START iteration=$iteration mode=$mode domain=$domain"
  timeout -k 12s 80s /home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/bin/python ai/scripts/verify_clock_rearm.py --reset-mode "$mode" --output "$output" > "$log" 2>&1
  status=$?
  printf '%s,%s,%s,%s,%s\n' "$iteration" "$mode" "$domain" "$status" "$output" >> "$base/rearm_outcomes.csv"
  echo "END iteration=$iteration status=$status"
  if [ "$status" -ne 0 ]; then exit "$status"; fi
done
