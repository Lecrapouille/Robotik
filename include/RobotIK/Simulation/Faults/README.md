# 📁 Simulation/Faults

[⏫ Simulation](../README.md)

A robot that works only when every device works is not tested. The fault injector makes devices fail at chosen times or at random. It only changes the availability of a resource: a skill cannot tell an injected fault from a real one. A skill that needs a failed resource cannot start, and the scheduler stops the running ones, so the behavior tree can react.

![UML class diagram of Simulation/Faults: FaultInjector owns scheduled Fault items and RandomFault items, and fails or restores resources of the ResourceManager that the SkillScheduler reads.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [Faults.hpp](Faults.hpp) | `Fault` (time, resource, disable), `RandomFault` (resource, rate), `FaultInjector` |

## 🎲 Repeatable

Random faults draw from their own stream of the seed (`Common/Random.hpp`): the same seed gives the same faults, and adding a fault does not change the other random streams.

## 🔗 See also

- [Resources](../../../../doc/architecture/08-resources.md)
- [Scenario file: faults](../../../../doc/reference/04-scenario-file.md)
