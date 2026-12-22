# 📁 Autonomy/Agents

[⏫ Autonomy](../README.md)

A learned policy, a simulated fly brain and a scripted player all work on lists of numbers, not on joints and grippers. An `Agent` reads an `AgentObservation` and writes an `AgentAction`, both flat lists of numbers in the order of the spaces of its environment. The environment says what each number means, so the same agent runs on any robot that has the same spaces. An agent sees neither MuJoCo, nor Compages, nor the files that built the world.

![UML class diagram of Autonomy/Agents: the Agent interface reads an AgentObservation and writes an AgentAction; your policy implements Agent; an Environment fills the observation.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [Agent.hpp](Agent.hpp) | the interface: one `update(observation, action)` |
| [AgentObservation.hpp](AgentObservation.hpp) | what the agent sees: numbers and their time |
| [AgentAction.hpp](AgentAction.hpp) | what the agent commands: numbers |

## ⏱ Real time

`make rt-witness` steps a learning environment with an `Agent` and checks that a step allocates nothing.

## 🔗 See also

- [Learning environments](../../Simulation/Learning/README.md)
- [The real-time core](../../../../doc/architecture/14-the-real-time-core.md)
