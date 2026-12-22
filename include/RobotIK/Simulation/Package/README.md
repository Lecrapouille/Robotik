# 📁 Simulation/Package

[⏫ Simulation](../README.md)

This is the top of the simulation: a scenario played from its start to its verdict. `SimulatedMission` derives from `Mission` and adds the cell, the story, the faults and the scenario logic of a plugin. `Simulation` owns a scenario, a simulated mission and the assertions; it steps and judges. The `Play` functions are the loops of robotik-run, shared by robotik-sim `--headless` and the C interface, so all three play a run the same way.

![UML class diagram of Simulation/Package: Play uses StandaloneSimulation and fills a RunReport; StandaloneSimulation owns a Simulation and a PluginSession; Factory owns Simulations; Simulation owns a Scenario, an AssertionEngine and a SimulatedMission; SimulatedMission derives from Mission, owns a RoboticCell, a FaultInjector, a Story and its spec, and calls the ScenarioLogic; your logic derives from ScenarioLogic.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [SimulatedMission.hpp](SimulatedMission.hpp) | a `Mission` with a `RoboticCell`, a story, faults and a scenario logic |
| [SimulatedMissionSpec.hpp](SimulatedMissionSpec.hpp) | a `MissionSpec` plus faults, story and parameters |
| [ScenarioLogic.hpp](ScenarioLogic.hpp) | the C++ of a plugin: `setup`, `act`, `simulate`, `observe`, `measure` |
| [Simulation.hpp](Simulation.hpp) | steps a scenario, evaluates the assertions, gives the verdict; `ended` signal |
| [StandaloneMission.hpp](StandaloneMission.hpp) | a simulated mission with its world in one call |
| [StandaloneSimulation.hpp](StandaloneSimulation.hpp) | a scenario with its world and its plugin in one call, without a window |
| [Play.hpp](Play.hpp) | `playRun`, `playExperiment`, `playFactory`, `openScenario`, `writeTrace` |
| [RunReport.hpp](RunReport.hpp) | the verdicts, metrics and how real the run was; JSON and text |
| [Factory.hpp](Factory.hpp) | several cells on one clock, joined by buffers |
| [EventGraph.hpp](EventGraph.hpp) | cycle time and critical circuit of a cell that repeats its work |
| [Liveness.hpp](Liveness.hpp) | can the GRAFCET of a cell block? (`--check`) |
| [ExternalSession.hpp](ExternalSession.hpp) | plays a scenario with another simulator, one JSON-RPC request at a time |
| [ExternalRuns.hpp](ExternalRuns.hpp) | plays the runs of an experiment with another simulator, on one connection |
| [Plugin/](Plugin/README.md) | loading of plugins across a C border |

## 🔁 The three sides of a step

A step of the scenario logic has three sides, kept apart by the types. `act(RobotContext&)` commands from the robot and its beliefs, without truth. `simulate(RoboticCell&)` is what the world does by itself. `observe(SimulatedMission const&)` reads the truth for the metrics and commands nothing. The logic publishes metrics; the assertions of the scenario file decide the verdict, never C++.

## 🔗 See also

- [One step](../../../../doc/architecture/03-one-step.md)
- [Hosts and plugins](../../../../doc/architecture/12-hosts-and-plugins.md)
- [Your first plugin](../../../../doc/tutorials/04-your-first-plugin.md)
