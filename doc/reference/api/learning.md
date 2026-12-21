# 🎲 Learning

[⏫ API reference](README.md)

Headers in `RobotIK/Simulation/Learning/`. See [Build reinforcement learning environments](../../guides/reinforcement-learning.md).

| Class | Role |
|-------|------|
| `Environment` | `reset(seed, observation)`, `step(action, observation)`, `observationSpace()`, `actionSpace()` |
| `Space` | Named, bounded dimensions (`add`, `add3`), with units; `privileged()` |
| `SimulationEnvironment` | A cell description (a scenario is one) + `ObservationBuilder` + `ActionAdapter` + `RewardEvaluator` |
| `ScenarioEnvironment` | A scenario file with no part to write: the action moves every joint of one robot, the observation is the joints and some conditions, the reward a weighted sum of conditions (`open(opened, spec)`; behind `rk_pool_open` and PyRobotIK) |
| `EnvironmentPool` | N environments on threads, derived seeds |
| `EpisodeLog` | JSON log of the episodes |
| `Agent` (`RobotIK/Autonomy/Agents/Agent.hpp`) | `Action update(Observation const&, Seconds)`: any brain |
