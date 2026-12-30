# 📁 Simulation/Package

[⏫ Simulation](../README.md)

A `Simulation` owns the scenario, cell, mission and assertion engine. It coordinates physics, story, perception, faults and plugin callbacks. The headless host and the C interface share the loops in `Play`.

![Simulation owns the cell and the mission that borrows it.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [ScenarioLogic.hpp](ScenarioLogic.hpp) | the C++ of a plugin: `setup`, `act`, `simulate`, `observe`, `measure` |
| [Simulation.hpp](Simulation.hpp) | steps a scenario, evaluates the assertions, gives the verdict; `ended` signal |
| [Play.hpp](Play.hpp) | `playRun`, `playExperiment`, `playFactory`, `openScenario`, `writeTrace` |
| [RunReport.hpp](RunReport.hpp) | the verdicts, metrics and how real the run was; JSON and text |
| [Factory.hpp](Factory.hpp) | several cells on one clock, joined by buffers |
| [EventGraph.hpp](EventGraph.hpp) | cycle time and critical circuit of a cell that repeats its work |
| [Liveness.hpp](Liveness.hpp) | can the GRAFCET of a cell block? (`--check`) |
| [ExternalSession.hpp](ExternalSession.hpp) | plays a scenario with another simulator, one JSON-RPC request at a time |
| [ExternalRuns.hpp](ExternalRuns.hpp) | plays the runs of an experiment with another simulator, on one connection |
| [Plugin/](Plugin/README.md) | loading of plugins across a C border |

## 🔁 The three sides of a step

A step of the scenario logic has three sides, kept apart by the types. `act(RobotContext&)` commands from the robot and its beliefs, without truth. `simulate(SimulatedCell&)` is what the world does by itself. `observe(Simulation const&)` reads the truth for the metrics and commands nothing. The logic publishes metrics; the assertions of the scenario file decide the verdict, never C++.

## 🔗 See also

- [One step](../../../../doc/architecture/03-one-step.md)
- [Hosts and plugins](../../../../doc/architecture/12-hosts-and-plugins.md)
- [Your first plugin](../../../../doc/tutorials/04-your-first-plugin.md)
