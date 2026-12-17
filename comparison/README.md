# SAC and Nav2–MPPI on one Gazebo host

This independent comparison runs **60 shared point goals × 2 methods**. It is separate from the 598-entry PPO/SAC study and LPC840 FollowPath. The frozen SAC seed-0 model uses AMCL-assisted goal features. Nav2 uses a map, NavFn and MPPI. Compare systems, not isolated local controllers. The 60 goals were selected before their primary runs from the unattempted pool using the rule in roster.json. Earlier planner/controller exposure is unresolved. Preserve the controller ledger and disclose any overlap before interpreting results.

## Install in a clean Ubuntu 24.04 x86-64 checkout

Use ROS Jazzy, Gazebo Harmonic, ros_gz, Navigation2 1.3.14, colcon and Python 3.12. Use Linux storage with symlinks. Do not source an older workspace or run a second simulator. The navigation stack uses the ROS packages and Stage C launch here, without the LPC launch or another watchdog. Obtain SAC-MPPI-runtime.tar.gz from Viết separately. It contains SAC, two pinned Jazzy overlays and the Navigation2 license. Only use the trusted archive with the exact digest below.

```bash
git clone -b integration/c4-evaluation-runtime --single-branch https://github.com/Thai-Khang-CE/Autonomous-Robot-Aplus.git ~/aplus-matched
cd ~/aplus-matched
echo "d1ef78d9b29024e8ab968d96d081190d35a224f9a861045f21faa3eef7b072c9  $HOME/SAC-MPPI-runtime.tar.gz" | sha256sum -c - && tar xzf ~/SAC-MPPI-runtime.tar.gz
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --base-paths src --packages-select robot_aplus_description robot_aplus_simulation --executor sequential
python3 -m venv ~/aplus-matched-env
source ~/aplus-matched-env/bin/activate
python -m pip install torch==2.15.0 --index-url https://download.pytorch.org/whl/cpu
python -m pip install stable-baselines3==2.9.2 gymnasium==1.4.0 numpy==2.5.5 PyYAML==6.0.4 pandas==3.1.1 matplotlib==3.11.2 pytest tabulate
bash comparison/study.sh bind
source comparison/env.sh
python comparison/check.py
```

Bind once before testing. It pins the absolute library path locally after checking the reference binary and patch. Keep this host-specific YAML change local. On a new shell activate the venv and source comparison/env.sh from the checkout root. A hash mismatch, missing library or failed overlay check requires investigation. Do not replace the expected binary hashes. Sources for both patches target navigation2 commit 58e4019eb149ed4387938d9cd13f38659b86f754.

## Validation only

Run the applicable stationary and safety checks on this host first. The previous host's B1b/C1 receipts do not certify this installation. Inspect the effective controller parameters, one command owner, candidate delivery, native zero, actual stop and dwell. Keep every failure. These commands can move the simulated robot.

```bash
bash comparison/study.sh validate mppi open-validation-00-00
bash comparison/study.sh validate sac open-validation-00-00
```

Also validate indoor-validation-02-08 and narrow-validation-01-08. Use separate sequential runs. Each creates a new ai/evidence/validation-* directory with the parameters and run/result.json. Tune only the MPPI controller in comparison/mppi.yaml on validation data. Start with the 56 × 0.05 s horizon, sampling and critics. Check controller timing, path deviation, saturated commands and recovery before attributing a failure to tuning. Keep the same AMCL, robot, costmap inputs, safety, goal scoring, 0.07 m/s and 0.15 rad/s limits, 0.12 m/s² and 0.60 rad/s² accelerations. No reversing. Do not change the SAC checkpoint or observation mapping. Internal approach tolerances differ. Both methods are scored by ground truth within 0.25 m with one stopped simulation second and a 120 s horizon.

## After host qualification, exposure review and authorization

No executable freeze is distributed. Record actual approval in comparison/experiment_protocol.yaml using protocol_status user_authorized_working_protocol and motion_authorization.granted_by_user true only when authorized for this study. Keep the selected profile, checkout, models, overlays and source unchanged from freeze through analysis. Execute from the repository root. Use BACKING_VOLUME=/ on native Linux or the actual backing mount on WSL.

```bash
bash comparison/study.sh freeze
bash comparison/study.sh preview
bash comparison/study.sh run
bash comparison/study.sh analyze
```

Expect 120 commands, 20 per method in each category. The runner records attempts under ai/evidence/matched-sac-mppi. Preserve ledger, archives and raw failures. A safety or infrastructure error stops the affected run. Never count it as a timeout, delete its ledger or automatically retry. Report actual denominators, paired success, collision, timeout, path length, successful time and approximate SPL. Treat repeated layouts as clusters. Historical evidence paths in YAML refer to the original repository workspace and are not bundled. No conclusion about performance transfers from LPC840.
