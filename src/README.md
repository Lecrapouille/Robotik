# 📁 The four libraries

[⏫ Project README](../README.md)

RobotIK is four libraries, one on top of the other. A robot in service needs only the first one; the simulator needs them all. Each library is one folder here, so the place of a file says which programs carry it.

This folder holds the code and the private headers. What a program may include is in [include/RobotIK/](../include/RobotIK/README.md).

![UML package diagram: viewer uses simulation, simulation uses autonomy, autonomy uses runtime. Beside each one, the third-party libraries that only its code includes.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../doc/README.md#-read-the-diagrams).

## 📄 Folders

| Folder | Library | Layers | What it is for |
|--------|---------|--------|----------------|
| [runtime/](runtime/README.md) | `robotik-runtime` | Common, Hal, Robot | what runs on the robot: joints, sensors, actuators, planned moves |
| [autonomy/](autonomy/README.md) | `robotik-autonomy` | Autonomy, Mission | what decides: skills, beliefs, plans, dialog, the job of a team |
| [simulation/](simulation/README.md) | `robotik-simulation` | Simulation | the simulated world: physics, cells, scenario files, plugins, learning |
| [viewer/](viewer/README.md) | `robotik-viewer` | Viewer | the 3D view, with OpenGL |

[libraries.mk](libraries.mk) holds what the four `.mk` files share: the warnings, the link options and the declaration of a library.

## 🧭 Rules

A library uses the ones below it, never the ones above. `make check-layers` compiles each file with only the layers that it may use, and the linker refuses a call to a library above.

The first word of an include says what it is. `"RobotIK/Robot/Robot.hpp"` is public. `"runtime/Common/Text.hpp"` is private: only the libraries and the tests can write it. Files of the same folder write the name alone.

## 🔗 See also

- [The layers](../doc/architecture/02-the-layers.md)
- [Source layout](../doc/architecture/15-source-layout.md)
- [apps/](../apps/README.md), [extensions/](../extensions/README.md), [bindings/c/](../bindings/c/README.md): what uses these libraries
