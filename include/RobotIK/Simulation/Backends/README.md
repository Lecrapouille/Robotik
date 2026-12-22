# 📁 Simulation/Backends

[⏫ Simulation](../README.md)

A backend is the engine that moves the robots. It implements the interfaces of Hal and uses only Common and Hal. `MujocoBackend` is a full physics engine. `ExternalWorld` is the world of another simulator: the other program owns the physics and the time, and RobotIK plays the scenario on what it sends.

![UML class diagram of Simulation/Backends: MujocoBackend implements RobotBackend and PhysicsWorld and uses MuJoCo; ExternalWorld implements PhysicsWorld and is fed by another simulator through a socket.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [Mujoco/](Mujoco/README.md) | `MujocoBackend`: one MuJoCo world shared by every robot and object |
| [External/](External/README.md) | `ExternalWorld`: the time, joints and poses sent by another simulator |

## 🧭 Rules

A backend sees a `RobotIo`, never `RobotRuntime`. The cell advances the shared physics once per period, between the writes and the reads of all robots.

## 🔗 See also

- [Backends](../../../../doc/architecture/07-backends.md)
- [External simulator](../../../../doc/reference/10-external-simulator.md)
