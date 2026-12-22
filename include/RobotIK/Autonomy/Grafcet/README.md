# 📁 Autonomy/Grafcet

[⏫ Autonomy](../README.md)

Automation engineers describe a machine with a GRAFCET (IEC 60848): a step does actions, and a transition fires when its condition is true. A GEMMA, the start and stop modes of a machine, is a GRAFCET of several graphs. RobotIK can drive the skills of a cell with such a chart, in place of a behavior tree. The chart is drawn with TimedPetriNetEditor and saved as `x.grafcet.json`.

![UML class diagram of Autonomy/Grafcet: GrafcetController reads a GrafcetSpec that names an x.grafcet.json file, uses the TimedPetriNetEditor engine, reads the CellContext for its conditions and requests skills from the SkillScheduler.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [GrafcetSpec.hpp](GrafcetSpec.hpp) | plain data: the chart file, when the run succeeds or fails, the operator buttons |
| [GrafcetController.hpp](GrafcetController.hpp) | loads the chart, fires the transitions at each tick, requests the skills of the active steps |

## 🧪 Check before a run

`robotik-run <s>.scenario.yaml --check` reads the chart and tells, without a run, whether the cell can block (a robot that waits for a machine that waits for the robot). The analysis is in `Simulation/Package/Liveness.hpp`.

## 🔗 See also

- [Cells and factories](../../../../doc/concepts/11-cells-and-factories.md)
- [Scenario file](../../../../doc/reference/04-scenario-file.md)
- [Glossary: GRAFCET](../../../../doc/reference/glossary.md)
