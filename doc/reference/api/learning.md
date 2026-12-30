# 🎲 Learning

[⏫ API reference](README.md)

Headers in `RobotIK/Simulation/Learning/`. See [Build reinforcement learning environments](../../guides/reinforcement-learning.md).

| Class | Role |
|-------|------|
| `Environment` | `reset(seed, observation)`, `step(action, observation)`, `observationSpace()`, `actionSpace()` |
| `Space` | Named, bounded dimensions (`add`, `add3`), with units; `privileged()` |
| `SimulationEnvironment` | `open(scenario or opened simulation, parts, timing)`: an `ObservationBuilder`, an `ActionAdapter` and a `RewardEvaluator`. The one cycle of every environment on a simulation: apply, hold for a control period, score, observe |
| `openScenarioEnvironment(opened, task)` | A `SimulationEnvironment` with three ready parts, for a scenario file: the action moves every joint of one robot, the observation is the joints and some conditions, the reward a weighted sum of conditions (`ScenarioTask`; behind `rk_pool_open` and PyRobotIK) |
| `EnvironmentPool` | N environments on threads, derived seeds |
| `EpisodeLog` | JSON log of the episodes |
| `Agent` (`RobotIK/Autonomy/Agents/Agent.hpp`) | `Action update(Observation const&, Seconds)`: any brain |
