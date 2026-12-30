# 🎲 Build reinforcement learning environments

[⏫ Guides](README.md)

RobotIK does **not** train policies. It gives stable, reproducible, window-free **environments** that a learning algorithm (in C++, or in another process) can drive. The same worlds and scenarios as the demos are used.

If the words *observation*, *action*, *reward*, *episode* are new, read [Reinforcement learning (RL)](../concepts/01-robotics-in-ten-minutes.md#-reinforcement-learning-rl) first.

## 🔁 The loop

![The policy sends an action, the simulation returns an observation and a reward.](images/rl-loop.svg)

`robotik::Environment` (`include/RobotIK/Simulation/Learning/Environment.hpp`):

| Operation | Does |
|-----------|------|
| `reset(seed, observation)` | Starts a reproducible episode, writes the first observation |
| `step(action, observation)` | Applies the action for a fixed time, advances the simulation, writes the next observation, returns the reward and the end, if any |
| `observationSpace()`, `actionSpace()` | Layout of the vectors: name, bounds, unit of each dimension |

Observations and actions are flat `float` vectors, written in place: a step allocates nothing.

### 📐 Spaces

```cpp
robotik::Space observation;
observation.add3("tip", -1.5f, 1.5f, "m")            // tip.x, tip.y, tip.z
           .add("holding", 0.0f, 1.0f)
           .add("delivered", 0.0f, 1.0f, "", true);  // privileged
```

A **privileged** dimension comes from the simulator ground truth: a real robot could not observe it. A policy that uses it is not deployable as is. `Space::privileged()` says so, and the log records it.

### 🏁 How an episode ends

`StepResult::end` has four values, because learning and evaluation treat them differently:

| `EpisodeEnd` | Meaning | Terminal state? |
|--------------|---------|-----------------|
| `Success` | The task is done | yes |
| `Failure` | The task cannot be done any more | yes |
| `TimeLimit` | The step budget is used up | no: the value of the next state still counts |
| `Aborted` | Technical stop (solver, invalid state) | no: the episode says nothing about the policy |

`terminated()` groups the first two, `truncated()` the last two.

## 🎬 An environment from a scenario

`robotik::SimulationEnvironment` turns a robot cell into an environment (a `Scenario` loaded from a file or built in C++), from three swappable parts:

![Inside an environment: ActionAdapter, Mission, ObservationBuilder, RewardEvaluator.](images/rl-environment.svg)

| Part | Role |
|------|------|
| `ObservationBuilder` | What the agent may know. Prefer sensors and the `Beliefs`; flag what comes from the ground truth |
| `ActionAdapter` | Turns the vector into commands (joint targets, gripper...). Does not advance time |
| `RewardEvaluator` | Scores the step from the simulation only, never from the display. Says when the task is over |

Each part has `setup` (once) and `reset` (each episode). Changing the observation (joints only, or camera) touches neither the action nor the reward.

```cpp
robotik::SimulationEnvironment::Parts parts;
parts.observation = std::make_unique<PickPlaceObservation>();
parts.action = std::make_unique<PickPlaceAction>();
parts.reward = std::make_unique<PickPlaceReward>();

robotik::EnvironmentTiming timing;
timing.physics_step = Seconds(0.01);
timing.control_period = Seconds(0.1);   // one action held for 10 physics steps
timing.max_steps = 100;                 // then TimeLimit

auto environment = robotik::require(robotik::SimulationEnvironment::open(
    robotik::require(robotik::loadScenario(path, assets)), std::move(parts), timing));
```

The scenario keeps its world, its faults and its perception policy. Its controller, `timeout`, `stop_when` and assertions are removed: the agent drives, the reward judges. An exception in a part or in the simulation ends the episode as `Aborted`; the reason is in `abortReason()`. `open` also takes a `Simulation` that is already open: nothing is then removed, and the end of the scenario stops the action in progress.

`reset(seed)` rebuilds the full initial state: joints, base, sensors (random streams included), resources, faults, object layout.

The three pick-and-place parts live in `demos/PickAndPlace/src/RlScenario.*` and are shared by the command-line pool and the simulator plugin.

When the task is "move the joints, read the joints, score with conditions", there is no part to write: `robotik::openScenarioEnvironment` ([ScenarioEnvironment.hpp](../../include/RobotIK/Simulation/Learning/ScenarioEnvironment.hpp)) takes an opened scenario and a `ScenarioTask`, and brings three ready parts to a `SimulationEnvironment`. The action is the target of each joint of the robot. The observation is the positions and the speeds of the joints, then the value of each condition of `observations`. The reward is the sum of the `rewards` conditions times their `weights`, plus `success` or `failure` when the scenario ends. `rk_pool_open` of the C interface and the `VectorEnv` of PyRobotIK use it. The conditions are compiled once: a typo stops the open. Its controller stays: a scenario whose controller runs a skill that reserves a joint of the robot is refused, so give it a `.rl.yaml` file without controller. The test `ScenarioEnvironment.MovesTheJointsAndRewardsTheConditions` shows the calls.

## 👯 Many environments

`robotik::EnvironmentPool` runs N environments on threads, behind contiguous buffers ready for a learner. Episode `k` of environment `i` uses the seed `master.derive(i).derive(k)`: any episode can be replayed alone, and the result does not depend on the number of threads.

An environment whose episode ends starts the next one in the same step, so its row of `observations()` holds the first observation of the new episode. `finalObservation(i)` keeps the last one of the old episode. An algorithm that estimates the value of a state needs it when the time limit cut the episode: the task was not over. `rk_pool_final_observations` gives it in the C interface.

```bash
./build/linux-gcc-debug/bin/robotik-demo-pick-and-place-rl --policy converged --envs 16 --threads 8 --episodes 32 \
    --log episodes.json
```

The command then replays the same batch on one thread and checks that the results are identical, bit for bit. The last column gives the end of each episode: `success`, `failure`, `time limit` or `aborted`.

### 📋 The log

`robotik::EpisodeLog` writes, in JSON, what is needed to compare and replay: RobotIK version and commit, scenario, policy, master seed, control period, step budget, both spaces (privileged dimensions included), then each episode: environment, index, seed, return, number of steps, end.

## 🤝 Environments and agents

Two different ideas:

| | What | Why |
|--|------|-----|
| **Many environments** (`env0` … `envN`) | Independent simulations, each with its world and seed | Collect faster, compare conditions, statistics |
| **Many agents** in one environment | Entities acting in the same world | Coordination, collective behaviour |

An agent is not always learned: an existing neural model (the fly brain), a classic controller or a trained policy all share the same surface, `robotik::Agent` (`include/RobotIK/Autonomy/Agents/Agent.hpp`): it receives an observation and returns an action.

Today `SimulationEnvironment` drives one robot. Several agents in one shared world are still to do.

## ✅ Checklist

| Question | Answer in RobotIK |
|----------|-------------------|
| Does a reset put every state back? | Yes: `Simulation::reset` (resources, faults, beliefs, then its cell: robot, sensors, objects), then `reset` of each part. Checked by a replay test |
| Explicit observation and action spaces? | `Space`: name, bounds, unit per dimension |
| Observations consistent with the available sensors? | Pick-and-place reads the robot beliefs; the only ground-truth dimension is flagged privileged |
| How long is an action applied? | `EnvironmentTiming::control_period`, a whole multiple of the physics step |
| Reward independent of the display? | `RewardEvaluator` sees only the simulation; no environment has a window |
| Natural end distinct from truncation and technical stop? | `EpisodeEnd`: `Success`, `Failure`, `TimeLimit`, `Aborted` |
| Experiments without GUI? | Yes: pool, headless, tests |
| Compare seeds and policies? | Seeds derived per environment and per episode; `EpisodeLog` in JSON |

### 🚧 Still to do

- A stable bridge to a Python process (C API over the pool, or bindings), in a repository of its own.
- Several agents in one environment.
