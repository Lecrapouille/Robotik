# 📁 Simulation/Learning

[⏫ Simulation](../README.md)

Reinforcement learning plays thousands of episodes by trial and error. An `Environment` gives the observations, takes the actions and returns a reward, all as lists of numbers written into the memory of the caller. `SimulationEnvironment` builds one from three parts that change separately: what the agent knows, how numbers become commands, and the reward. `ScenarioEnvironment` makes one from a scenario file and conditions, without C++. An `EnvironmentPool` steps many of them together in shared arrays.

![UML class diagram of Simulation/Learning: EnvironmentPool owns Environment objects described by a Space; SimulationEnvironment and ScenarioEnvironment implement Environment; SimulationEnvironment owns an ObservationBuilder, an ActionAdapter and a RewardEvaluator; ScenarioEnvironment owns a Simulation.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [Environment.hpp](Environment.hpp) | the `Environment` interface, `StepResult` and `EnvironmentPool` |
| [SimulationEnvironment.hpp](SimulationEnvironment.hpp) | an environment of three parts: `ObservationBuilder`, `ActionAdapter`, `RewardEvaluator` |
| [ScenarioEnvironment.hpp](ScenarioEnvironment.hpp) | an environment from a scenario file and conditions (behind `rk_pool_open`) |
| [Space.hpp](Space.hpp) | the name, limits and unit of each number of an observation or an action |
| [EpisodeLog.hpp](EpisodeLog.hpp) | saves the seed, policy, spaces and results of episodes, to compare or replay them |

## ⏱ Real time

The buffers are sized once. `make rt-witness` checks that a step of an environment with an `Agent` allocates nothing.

## 🔗 See also

- [Agents](../../Autonomy/Agents/README.md)
- [The real-time core](../../../../doc/architecture/14-the-real-time-core.md)
