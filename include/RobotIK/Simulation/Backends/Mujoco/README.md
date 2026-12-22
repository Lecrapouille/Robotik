# 📁 Simulation/Backends/Mujoco

[⏫ Simulation/Backends](../README.md)

Two arms that pass a part, or a robot that pushes a box, must touch each other in one physics. So each robot model becomes its own group of bodies in one shared MuJoCo world, with the objects of the cell. `MujocoBackend` is at the same time the `RobotBackend` of each robot (joint commands in, measures out) and the `PhysicsWorld` of the cell (rays, contacts, poses, welds).

![UML class diagram of Simulation/Backends/Mujoco: MujocoBackend implements RobotBackend and PhysicsWorld, reads MujocoOptions and ChainOptions, adds FreeBox objects, uses RobotIo and the MuJoCo library.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [MujocoBackend.hpp](MujocoBackend.hpp) | `MujocoBackend`, `MujocoOptions` (time step, floor, friction, damping), `ChainOptions`, `FreeBox` |

## ⏱ Real time

`write`, `read`, `advance` and the queries are `noexcept`. Loading a robot and compiling the model happen before the run.

## 🔗 See also

- [Backends](../../../../../doc/architecture/07-backends.md)
- [World file: physics](../../../../../doc/reference/02-world-file.md)
