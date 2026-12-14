#!/usr/bin/env bash
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/simulator_stability_evidence/install/setup.bash
export PYTHONPATH="$PWD/ai/src:$PWD/ai/scripts:$PYTHONPATH"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export QT_QPA_PLATFORM=offscreen LIBGL_ALWAYS_SOFTWARE=1
base=/home/nvviet05/robot_aplus_ws/subscription_recovery_evidence
test ! -e "$base/policy_checked_outcomes.csv" || exit 99
printf 'iteration,domain,exit_code,output\n' > "$base/policy_checked_outcomes.csv"
for iteration in $(seq 1 10); do
  domain=$((150+iteration))
  export ROS_DOMAIN_ID="$domain"
  export GZ_PARTITION="robot_aplus_qualification_b81_policy_checked_${iteration}"
  output="$base/policy_checked_${iteration}"
  log="$base/policy_checked_${iteration}_run.log"
  test ! -e "$output" && test ! -e "$log" || exit 98
  echo "START iteration=$iteration domain=$domain"
  timeout -k 12s 85s /home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/bin/python ai/scripts/verify_policy_navigation.py --phase preflight --output "$output" > "$log" 2>&1
  status=$?
  printf '%s,%s,%s,%s\n' "$iteration" "$domain" "$status" "$output" >> "$base/policy_checked_outcomes.csv"
  echo "END iteration=$iteration status=$status"
  if [ "$status" -ne 0 ]; then exit "$status"; fi
done
