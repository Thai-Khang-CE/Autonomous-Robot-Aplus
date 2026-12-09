# B56: pre-arm gate decision

**Clock recovery is confirmed at no-motion level; SAC motion is not yet allowed.** A single clock source and fresh data are prerequisites for worker/arm. Gazebo/ROS clock rewind or downstream reset must invalidate the old epoch, disarm and make candidates zero. The original **0,85 s** stop threshold is unchanged.

| Item | Result |
|---|---|
| B51 preserve Git and original FAIL | PASS: .gitattributes, B45–B50 reports, SAC pre-arm FAIL and raw evidence retained; checkpoints not overwritten |
| B52 clock bridge, launch ordering, clock source | PASS for fixture: duplicate sources reproduced rewinds; Gazebo reset may be invisible on ROS clock; historical PID unidentified |
| B53 trace before worker | PASS: wall monotonic, ROS/GZ sim, publisher topology, launch/reset/launch-stop events |
| B54 reproduce without commands different from 0 | PASS: duplicates rewind clock, no /cmd_vel owner |
| B55 root correction and tests | PASS for unit and no-motion: wait for topology, direct Gazebo clock, invalidate epoch, 145 pytest, 2-package build |
| B56 arm after reset with real supervisor | NOT RUN: arm after world reset was not requested in the live process; full safe motion gate cannot be claimed |

Remaining risks: arm rejection after reset has not been observed in the real supervisor; the real worker with SAC checkpoint after recovery has not been tested. The Python WorldControl request timed out despite clock evidence of reset; service response needs verification in the next experiment. No PPO/SAC closed-loop, motion, training, hardware, benchmark, push, merge or main/Overleaf changes. The next motion step requires gate reassessment and separate approval.
