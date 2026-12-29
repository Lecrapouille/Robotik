# 🧪 simulation

[⏫ The four libraries](../README.md)

To test a job, the world around the robot must exist too: objects that fall, people who walk, faults that come at the wrong time. `librobotik-simulation` builds this world, plays a scenario file in it and gives the verdict. It draws nothing.

![UML package diagram of src/simulation: Learning and Package/Plugin use Package; Package uses Story, Scenario, Faults and Cell; Cell uses Scene and Backends; only Backends/Mujoco includes MuJoCo and only ConfigNode.cpp the YAML reader.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../doc/README.md#-read-the-diagrams).

## 📄 Folders

| Folder | Public headers | What the code here adds |
|--------|----------------|-------------------------|
| `Package/` | [Package](../../include/RobotIK/Simulation/Package/README.md) | a scenario from its start to its verdict, and the loops of `robotik-run` |
| `Package/Plugin/` | [Plugin](../../include/RobotIK/Simulation/Package/Plugin/README.md) | loads the library of a plugin, and checks its build (`PluginManager`) |
| `Scenario/` | [Scenario](../../include/RobotIK/Simulation/Scenario/README.md) | one reader per kind of file (`World.cpp`, `StoryReader`, `MissionFile`) |
| `Cell/` | [Cell](../../include/RobotIK/Simulation/Cell/README.md) | the robots and the objects in one physics (`CellPhysics`), how a gripper holds (`Grasp/GraspModel.hpp`), the C++ of a robot (`RobotSource`) |
| `Backends/` | [Backends](../../include/RobotIK/Simulation/Backends/README.md) | MuJoCo, wheels without physics, another simulator |
| `Scene/` | [Scene](../../include/RobotIK/Simulation/Scene/README.md) | the 3D world as data, for a view that may come |
| `Assets/`, `Config/` | [Assets](../../include/RobotIK/Simulation/Assets/README.md), [Config](../../include/RobotIK/Simulation/Config/README.md) | finds a robot model by its name; the only YAML reader |
| `Story/`, `Faults/`, `Learning/` | [Story](../../include/RobotIK/Simulation/Story/README.md), [Faults](../../include/RobotIK/Simulation/Faults/README.md), [Learning](../../include/RobotIK/Simulation/Learning/README.md) | the people, the breakdowns, many copies for a policy that learns |

## 🧭 Rules

- An error of a file is a `Result` with the place of the error, never an exception.
- No demo here: no object, tool or task of a plugin.
- No OpenGL: a view attaches to the `SceneFeed` that the cell publishes.

## 🔗 See also

- [One step of a run](../../doc/architecture/03-one-step.md)
- [Truth and belief](../../doc/architecture/10-truth-and-belief.md)
- [Backends](../../doc/architecture/07-backends.md)
