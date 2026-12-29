# 📁 RobotIK public headers

[⏫ Project README](../../README.md)

These folders hold the public headers of RobotIK. A program includes them as `RobotIK/<Layer>/<File>.hpp`. Each folder is one layer. A layer uses the layers below it and never the layers above it, so a program on a real robot takes the bottom layers only and needs no simulator, no 3D world and no window. `make check-layers` compiles every header where only the layers below it exist: an include upwards stops the build.

The implementation and the private headers are in `src/`, in one folder per library: `runtime/`, `autonomy/`, `simulation/` and `viewer/`. The shared libraries export `include/` only.

![UML package diagram of the layers: Viewer uses Simulation, Simulation uses Mission and Robot, Mission uses Autonomy and Robot, Autonomy uses Robot, Robot uses Hal, and every layer uses Common.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [Common/](Common/README.md) | SI units, poses, `Result`, `Signal`, conditions, metrics, random seeds |
| [Hal/](Hal/README.md) | the hardware abstraction layer: what a simulator or a motor driver implements |
| [Robot/](Robot/README.md) | the robots: joints, sensors, actuators, kinematics, planned moves, a team of robots |
| [Autonomy/](Autonomy/README.md) | what decides: beliefs, skills, behavior tree nodes, PDDL planner, GRAFCET, perception, dialog |
| [Mission/](Mission/README.md) | the job of a team of robots, the same on real robots and in the simulator |
| [Simulation/](Simulation/README.md) | physics engines, the simulated cell, scenario files, plugins, learning environments |
| [Viewer/](Viewer/README.md) | 3D drawing with OpenGL, the only layer that needs a GPU |
| [RobotIK.hpp](RobotIK.hpp) | includes the types that a C++ program uses most often |

## 📚 Layers and libraries

Four shared libraries follow the layers. A program links only the libraries of the layers it includes.

| Library | Layers | Needs |
|---------|--------|-------|
| librobotik-runtime | Common, Hal, Robot | Pinocchio; no MuJoCo, no Compages world, no YAML; compiles with `-fno-exceptions` |
| librobotik-autonomy | Autonomy, Mission | librobotik-runtime, BlackThorn, Kairos |
| librobotik-simulation | Simulation | librobotik-autonomy, MuJoCo, Compages world, YAML |
| librobotik-viewer | Viewer | librobotik-simulation, OpenGL, the Compages renderer |

Autonomy and the Simulation layer never see each other. A skill therefore cannot read the ground truth of the simulator, and the same decision code runs on a real robot. `make rt-witness` links a program with librobotik-runtime alone and refuses any OpenGL symbol below the viewer.

## 🔗 See also

- [The layers](../../doc/architecture/02-the-layers.md)
- [Source layout](../../doc/architecture/15-source-layout.md)
- [API reference](../../doc/reference/api/README.md)
- [Glossary](../../doc/reference/glossary.md)
