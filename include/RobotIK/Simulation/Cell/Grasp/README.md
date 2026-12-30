# 📁 Simulation/Cell/Grasp

[⏫ Simulation/Cell](../README.md)

"Is the cube in the box?" needs the free space inside the box, between its walls and above its floor. These free functions compute it for an open box whose sides follow the world axes, and test whether a part fits, rests inside, or goes through a wall. The cell uses them for the query `(inside a b)` and for the objects that a gripper releases.

![UML class diagram of Simulation/Cell/Grasp: the ContainerBounds functions give a ContainerInner; the SimulatedCell uses them.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [ContainerBounds.hpp](ContainerBounds.hpp) | `ContainerInner` (half widths, floor and rim heights) and the tests `fitsInside`, `restsInside`, `penetratesContainer`, `dropInto` |

## 🚧 Limits

The box must be aligned with the world axes. A box turned around z or tilted is not supported.

## 🔗 See also

- [Scenario file: queries](../../../../../doc/reference/04-scenario-file.md)
