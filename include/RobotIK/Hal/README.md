# 📁 Hal

[⏫ RobotIK public headers](../README.md)

A robot moves in MuJoCo today and on real motors tomorrow. The code above must not see the difference. Hal (hardware abstraction layer) is the small contract between the two sides: the robot writes joint commands and reads measurements, and a backend (a physics engine or a motor driver) does the rest.

Hal knows neither the robot class nor the simulator. A backend sees a `RobotIo`, a view on the joint arrays, never the `RobotRuntime`. So a driver of real motors can go in librobotik-runtime without any simulation code.

![UML class diagram of Hal: the interfaces RobotBackend, PhysicsWorld and Clock; RobotIo used by RobotBackend; SimulatedClock and SteadyClock derive from Clock; readings derive from Measurement.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [RobotBackend.hpp](RobotBackend.hpp) | the interface of the motors of one robot: `attach`, `reset`, `write`, `read`, `time`, `getHealth` |
| [RobotIo.hpp](RobotIo.hpp) | the joint commands in and the measures out, as the backend sees them |
| [PhysicsWorld.hpp](PhysicsWorld.hpp) | what only a simulator does: advance the physics, rays, contacts, body poses, welds |
| [Clock.hpp](Clock.hpp) | the one time of a mission: `SimulatedClock` follows the physics, `SteadyClock` follows the wall |
| [Pacer.hpp](Pacer.hpp) | when the host does the next step: as fast as possible, real time, or the hardware period |
| [JointTypes.hpp](JointTypes.hpp) | `JointId`, joint kinds, command modes, the handles `Revolute` and `Prismatic` |
| [Measurements.hpp](Measurements.hpp) | the header of every reading (time, frame, validity) and the readings of each sensor kind |
| [ToolMount.hpp](ToolMount.hpp) | which link of a robot and which frame of a tool join when the tool is mounted |

## ⏱ Real time

The methods of the cycle are `noexcept`: `write`, `read`, `time`, `getHealth`, `PhysicsWorld::advance` and its queries, `Clock::now`. A driver reports a lost link with `getHealth()`, never with an exception. On hardware there is no `PhysicsWorld`: `RobotRuntime::getPhysics` returns null.

In a simulation, the cell advances the shared `PhysicsWorld` once per period, between the writes and the reads of all robots.

## 🔗 See also

- [Backends](../../../doc/architecture/07-backends.md)
- [Time](../../../doc/architecture/04-time.md)
- [The real-time core](../../../doc/architecture/14-the-real-time-core.md)
