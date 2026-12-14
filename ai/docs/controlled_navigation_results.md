# B1b — Controlled navigation results

**NOT RUN — B1a gate not met.** No low-speed motion, PPO, SAC or goal-navigation tests were run in Gazebo. There are no motion trajectories, outcomes, stopping times from movement or Gazebo metrics to compare with numerical 2D simulation.

B1a used `baseline.sdf` for zero-only checks and maintained a stationary pose. The world declares a 12 × 10 m floor, with no perimeter walls in source. The scan during verification had 360/360 `+Inf`, outside the adapter's default policy. Before motion cases, the no-return convention and a verifiable safety boundary require validation. Historical checkpoints were not loaded for these cases. [Missing criteria](downstream_stop_verification.md)
