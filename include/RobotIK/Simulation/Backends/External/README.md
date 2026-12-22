# 📁 Simulation/Backends/External

[⏫ Simulation/Backends](../README.md)

Some teams already have a simulator (Gazebo, a game engine) and want the scenarios and the assertions of RobotIK on top of it. `ExternalWorld` is that bridge: it simulates nothing. A host writes into it what the other simulator sends (its time, the base and the joints of each robot, the poses of the props), and the robots read it through a member backend.

![UML class diagram of Simulation/Backends/External: ExternalWorld implements PhysicsWorld and gives one member RobotBackend per robot; ExternalSession writes into it what another simulator sends over JSON-RPC.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [ExternalWorld.hpp](ExternalWorld.hpp) | `ExternalWorld`: setters for time, bases, joints, poses and values; `member(robot)` |

## 🚧 Limits

There are no rays and no contacts: the other simulator owns them. Sensors that need rays get no values here.

## 🔗 See also

- [External simulator](../../../../../doc/reference/10-external-simulator.md)
- [Package/ExternalSession.hpp](../../Package/ExternalSession.hpp)
