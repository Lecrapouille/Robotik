# 📁 Simulation/Cell

[⏫ Simulation](../README.md)

A cell is the place where robots work, as in a factory. `RoboticCell` derives from `RobotTeam` and adds what only a simulation has: the objects, the shared physics, the Compages world, one `RobotScene` per robot, and the ground truth with its queries (`requirePose`, `requireQuery("inside", {a, b})`). A `Mission` adds the decisions on top of it. `StandaloneCell` opens a cell with its world in one call, for a program that controls the robots itself.

![UML class diagram of Simulation/Cell: RoboticCell derives from RobotTeam, owns its CellDesc, its RobotScene objects and a SceneFeed, knows a PhysicsWorld and the Compages world, uses ContainerBounds; StandaloneCell owns a RoboticCell.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [CellDesc.hpp](CellDesc.hpp) | plain data: entities, sensors, actuators, physics; filled by a program or a world file |
| [RoboticCell.hpp](RoboticCell.hpp) | the simulated cell: physics, scenes, truth, world queries, `connect`, `step` |
| [StandaloneCell.hpp](StandaloneCell.hpp) | a cell and its world in one call, without a mission |
| [Grasp/](Grasp/README.md) | the free space inside an open box |

## 🧭 Rules

The truth is for metrics, assertions and rewards. Devices are added before `RoboticCell::connect`, which activates the runtimes. A device fixed to the cell (camera, microphone) is `cell.<device>`, held by a robot without joints, `getDevices()`, that is not in `robots()`.

## 🔗 See also

- [Cells and factories](../../../../doc/concepts/11-cells-and-factories.md)
- [World file](../../../../doc/reference/02-world-file.md)
- [Truth and belief](../../../../doc/architecture/10-truth-and-belief.md)
