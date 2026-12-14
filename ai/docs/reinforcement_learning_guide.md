# Quick learning guide – Robot Aplus Week 9 (for Nguyễn Văn Viết)

This document explains concepts through the project's own code. Each section includes the idea, its location
in the code, and how to check it yourself.

---

## 1. What is a Gymnasium environment?

An *environment* is the “world” with which the agent interacts. Gymnasium defines two functions:

```python
obs, info = env.reset(seed=..., options=...)
obs, reward, terminated, truncated, info = env.step(action)
```

In this project: `src/robot_aplus_rl/navigation_env.py`, class `Navigation2DEnv(gym.Env)`.

- `reset()` selects a scenario (obstacles, start position, goal) and returns the first observation.
- `step(action)` moves the robot for 0,2 s, checks for collision/goal arrival, and computes reward.

Check it yourself:

```bash
.venv/Scripts/python.exe -c "from robot_aplus_rl import Navigation2DEnv; e=Navigation2DEnv(); o,i=e.reset(seed=0); print(o, i['scenario_id'])"
```

## 2. Observation space and action space

**Observation** (what the robot “sees”) – 11 `float32` values, declared using `spaces.Box`:

| Index | Meaning | Range |
|---|---|---|
| 0–7 | 8 range rays (0°, 45°, …, 315° relative to robot heading) divided by 3,5 m | [0, 1] |
| 8 | distance to goal divided by the 6√2 m diagonal | [0, 1] |
| 9, 10 | sin α, cos α where α is the goal angle relative to robot heading | [-1, 1] |

Why use sin/cos instead of α? Because α jumps from +π to −π (discontinuous), whereas (sin α, cos α) is
continuous – making it easier for a neural network to learn.

The robot is **not** given obstacle coordinates (“privileged” information), only what real sensors
can measure. This matters for later transfer to a real robot.

**Action** – 2 values in [-1, 1]: `(u_v, u_ω)`, converted to actual velocities in
`action_to_velocity()`:

```python
v = (u_v + 1) / 2 * 0.35   # forward only, 0..0.35 m/s
w = u_w * 1.5              # turn -1.5..1.5 rad/s
```

## 3. Differential-drive robot kinematics

In `geometry.py`, function `unicycle_step`:

```python
x' = x + v cos(θ) dt
y' = y + v sin(θ) dt
θ' = wrap(θ + ω dt)
```

`wrap_angle` maps the angle into [-π, π). The robot has radius 0,18 m, so collision checking must use
a **circle**, not a point: `first_contact_fraction` “inflates” obstacles by 0,18 m and then checks
the line segment travelled by the robot in one step (swept test) – preventing the robot from “passing through”
thin obstacles.

Related test: `tests/test_geometry.py`.

## 4. Reward shaping

`rewards.py`:

```
r = 10·(d_t − d_{t+1}) + 20·[goal reached] − 20·[collision] − 0.05
```

- First term: reward for **approaching** the goal, penalty for moving away. Its sum over an episode
  equals only `10·(d_0 − d_T)`, so the agent cannot “cheat” by moving back and forth.
- +20 for reaching the goal, −20 for a collision, −0,05 per step to avoid wasting time.
- Terminal rewards/penalties are paid **once** only: calling `step()` after termination raises an error.

Test: `tests/test_reward.py`.

## 5. Episode and timestep

- **Timestep (step)**: one call to `step()` = 0,2 s of simulation.
- **Episode**: from `reset()` until `terminated` (goal reached or collision) or `truncated`
  (250 steps elapsed). `info["outcome"]` indicates `success`, `collision` or `timeout`.
- “Training for 200 000 steps” means 200 000 calls to `step()`, spanning thousands of episodes.

## 6. PPO – on-policy learning

PPO (`configs/ppo.yaml`) uses **data just collected using the current policy itself**:

1. Run 8 environments in parallel, each for 256 steps → 2048 experience steps (*rollout*).
2. Compute advantage (GAE, λ = 0,95) – whether the action is better or worse than average.
3. Update the network for 10 epochs on those 2048 samples, with a “clip” of 0,2 so the policy does not change too
   much at once.
4. **Discard** the old data and collect a new rollout.

Advantage: stable, simple. Disadvantage: requires many environment steps because data is used only once.

## 7. SAC – off-policy learning and replay buffer

SAC (`configs/sac.yaml`) stores **every** transition `(s, a, r, s', done)` in a **replay buffer**
(up to 300 000 samples) and randomly selects 256 old samples at each step for an update:

- First 5 000 steps: random actions to fill the buffer (`learning_starts`).
- Two Q networks (critics) estimate values; the actor learns actions that maximize Q + entropy.
- `ent_coef: auto` automatically adjusts the level of “curiosity” (entropy).

Advantage: better data reuse (each sample is used multiple times). Disadvantage: every step includes a network
update → much slower in real time on CPU (measured at ~16 ms/update when running
alone on this machine).

## 8. How does training loss differ from episodic return?

- **Loss** (in `logs/progress.csv`, for example `train/value_loss`, `train/actor_loss`) measures how well
  the network fits a *changing* target. Decreasing loss does **not** mean the robot is better.
- **Episodic return** (total reward for an episode, in `training_episodes.csv`) reflects
  behavior. But return can also be high from approaching the goal and then colliding (progress reward is still earned).

## 9. How does evaluation differ from training?

| | Training | Evaluation |
|---|---|---|
| Scenarios | random, seed 0..10⁶ | **fixed**, seed 2 000 000+ (never used for training) |
| Actions | random (for exploration) | **deterministic** (mean action) |
| Purpose | update the network | measure actual effectiveness |

There is also a *validation* set (seed 1 000 000+, 30 scenarios) for monitoring during training
and selecting `best_model.zip`; the *test* set is used only for final results.

## 10. Why is success rate more important than reward?

The actual objective is **reaching the goal safely**. A policy may earn a fairly high reward by approaching
the goal and then colliding. The report therefore uses:

- Success rate SR = number of successes / total number of episodes,
- Collision rate CR, timeout rate,
- path length, time to goal, approximate SPL.

With 150 episodes, SR has uncertainty; the project reports a Wilson 95 % confidence interval (`evaluation.py`).

## 11. What does a checkpoint contain?

`final_model.zip` / `best_model.zip` (Stable-Baselines3) is a zip file containing:

- `policy.pth`: network weights (actor, critic),
- `policy.optimizer.pth`: Adam optimizer state,
- `data`: hyperparameters, observation/action space, steps run (`num_timesteps`).

The SAC replay buffer is **not** included in the zip (save it separately to resume training
identically). Script `train.py` checks automatically: reload the zip and compare actions on 64 observations
– results are recorded in `run_info.json → reload_check`.

## 12. Run it yourself

```bash
cd ~/projects/robot-aplus-week9-rl
.venv/Scripts/python.exe -m pytest                                 # 45 tests
.venv/Scripts/python.exe scripts/train.py --algo ppo --timesteps 4096 --label smoke --seed 0
.venv/Scripts/python.exe scripts/evaluate.py --policy heuristic
```

Then inspect `results/ppo/smoke_seed0/run_info.json` and `results/evaluation/episodes/heuristic.csv`.
