# 📁 Simulation/Scenario

[⏫ Simulation](../README.md)

A run is described by files that name each other. A world file says what exists. A scenario names its world and says what happens, when the run stops and what is checked. An experiment runs several versions of a scenario. A factory joins several scenarios by buffers. These headers read the files into plain C++ data and judge the assertions. A file error is a `Result` with the file and the key, never an exception.

![UML class diagram of Simulation/Scenario: loadWorld reads x.world.yaml and fills a CellDesc; loadScenario reads x.scenario.yaml into a Scenario that owns AssertionSpec items judged by the AssertionEngine; loadExperiment reads x.experiment.yaml into an Experiment that overrides a Scenario; loadFactory reads x.factory.yaml into a FactoryDesc.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [World.hpp](World.hpp) | `loadWorld`: a world file into a `CellDesc` |
| [Scenario.hpp](Scenario.hpp) | `Scenario` and `loadScenario`: world, mission, timeout, `stop_when`, assertions, inputs |
| [Assertions.hpp](Assertions.hpp) | `AssertionSpec` and `AssertionEngine`: what is checked and in which phase |
| [Experiment.hpp](Experiment.hpp) | cases and seeds of an experiment, and the plan of its runs |
| [FactoryFile.hpp](FactoryFile.hpp) | a factory file: cells and buffers; flow-shop table |
| [Trajectory.hpp](Trajectory.hpp) | reads and writes a file of saved targets |
| [DialogFile.hpp](DialogFile.hpp) | the `dialog:` section, `x.llm.yaml` and `x.dialog_script.yaml` |
| [PackagePath.hpp](PackagePath.hpp) | resolves a path from the package root and keeps it inside the package |
| [FileRole.hpp](FileRole.hpp) | the role of a file from the end of its name (`.world.yaml`, `.scenario.yaml`...) |

## 🧭 Rules

Paths in a file start at the package root, the folder of `plugin.yaml`. An absolute path is refused, and a path that leaves the package is refused.

## 🔗 See also

- [Design a scenario](../../../../doc/guides/design-a-scenario.md)
- [World file](../../../../doc/reference/02-world-file.md)
- [Scenario file](../../../../doc/reference/04-scenario-file.md)
- [Experiment file](../../../../doc/reference/08-experiment-file.md)
- [Factory file](../../../../doc/reference/09-factory-file.md)
