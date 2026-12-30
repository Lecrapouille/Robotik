# 📁 Simulation

[⏫ RobotIK public headers](../README.md)

Everything that only a simulator has lives here: the physics engines, the 3D world of the robot, the simulated cell with its ground truth, the files of a run, the people of a story, the injected faults, the plugins and the learning environments. All of it is librobotik-simulation. The folders are layers too: Backends and Scene stand on Robot and Hal, Cell on them, and Package on top combines the cell with the mission.

![UML package diagram of Simulation: Learning uses Package; Package uses Mission, Scenario, Story, Faults and Cell; Scenario uses Cell; Cell uses Scene, Backends and Assets; Scene uses Robot; Backends implement Hal.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [Backends/](Backends/README.md) | physics engines: MuJoCo, and the world of another simulator |
| [Scene/](Scene/README.md) | the robot in the Compages world, and `SceneFeed`, what a view follows |
| [Assets/](Assets/README.md) | asset packs, the resolver of model names |
| [Config/](Config/README.md) | `ConfigNode`, the editable YAML tree that every file reader uses |
| [Cell/](Cell/README.md) | `SimulatedCell`: robots, objects, physics, truth and world queries |
| [Story/](Story/README.md) | people, vehicles or animals played by a story |
| [Faults/](Faults/README.md) | devices that fail at chosen times or at random |
| [Scenario/](Scenario/README.md) | world, scenario, experiment and factory files; assertions |
| [Package/](Package/README.md) | `SimulatedMission`, `Simulation`, scenario logic, the loops of robotik-run, plugins |
| [Learning/](Learning/README.md) | environments for reinforcement learning, and pools of them |

## 🧭 Rules

The simulation knows no view: no view parameter exists below Viewer. The look of each thing is data in the world (URDF visuals, `ecs::Shape`, `ecs::ActorLook`...), and the cell publishes a `SceneFeed` that a view may attach to at any time. A view never changes a run.

## 🔗 See also

- [The layers](../../../doc/architecture/02-the-layers.md)
- [Worlds, scenarios, experiments](../../../doc/concepts/02-worlds-scenarios-experiments.md)
