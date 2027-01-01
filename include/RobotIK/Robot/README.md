# 📁 Robot

[⏫ RobotIK public headers](../README.md)

This layer describes the robots as they exist on hardware: joints, sensors, actuators, kinematics and the resources that skills reserve. It knows no physics engine, no 3D world and no ground truth. The simulated cell adds those on top of `RoboticCell`.

Two classes share one robot, on purpose. A skill gets a `Robot`: it reads the measures and sends commands, nothing more. The program that runs the robot owns a `RobotRuntime`, which owns that `Robot` and alone holds what a skill must not touch: the backend, the true base, and the values that only the sensors write. A `RoboticCell` runs several robots together with one clock and one shared `ResourceManager`.

![UML class diagram of Robot: RoboticCell owns RobotRuntime objects and shares a ResourceManager and a Clock; RobotRuntime owns a Robot, a RobotBackend and knows a PhysicsWorld; Robot owns a JointSet, a Kinematics, a SensorSet and an ActuatorSet; TeachPendant and TrajectoryPlayer use a Robot.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [RoboticCell.hpp](RoboticCell.hpp) | the robots of one work area: resources, devices fixed to the area, one clock, the order of a step |
| [RobotRuntime.hpp](RobotRuntime.hpp) | runs one robot: backend, true base, writable sensors, life cycle `CONFIGURED` then `ACTIVE` |
| [Robot.hpp](Robot.hpp) | what a skill sees of one robot: joints, base estimate, sensors, actuators, frame poses |
| [Joints.hpp](Joints.hpp) | `JointSet`: one array per quantity (position, target, effort), indexed by `JointId` |
| [Kinematics.hpp](Kinematics.hpp) | frame poses and inverse kinematics (IK) with Pinocchio |
| [Axis.hpp](Axis.hpp) | one joint with its robot: `shoulder.moveTo(0.3_rad)` |
| [Frame.hpp](Frame.hpp) | one link with its robot: `flange.pose()` |
| [Hardware.hpp](Hardware.hpp) | the motors behind the joints, and what a real machine must have to start |
| [LinkRef.hpp](LinkRef.hpp) | a link found once by name, then read without a search |
| [Devices.hpp](Devices.hpp) | `DeviceSet`: the named sensors or actuators of a robot, each one a resource |
| [Actuators.hpp](Actuators.hpp) | `Motor`, `JointGroup`, `VacuumGripper`, `Speaker` |
| [RobotSetup.hpp](RobotSetup.hpp) | what a robot has besides its model, as data: posture, joint limits, actuators; `configure` checks it, then applies it |
| [Resources.hpp](Resources.hpp) | `ResourceManager`: which device is free, failed or reserved by a skill |
| [Fidelity.hpp](Fidelity.hpp) | how real a run is: physics, perception, hearing, localization |
| [TeachPendant.hpp](TeachPendant.hpp) | move a robot in small steps (jog) and record positions |
| [Trajectory.hpp](Trajectory.hpp) | waypoints and trajectories in joint space or in Cartesian space |
| [TrajectoryPlayer.hpp](TrajectoryPlayer.hpp) | plays a trajectory, one smooth move per waypoint |
| [Motion/](Motion/README.md) | moves planned before the robot moves, then played from a table |
| [Sensors/](Sensors/README.md) | camera, IMU, range scanner, force sensor, microphone, noise and delay |

## 🧭 Rules

Devices and the backend are added while the runtime is `CONFIGURED`. After `activate`, adding one throws `std::logic_error`, and a step of a robot without sensors allocates nothing (`make rt-witness`). `Robot::base()` is the estimated base; the sensors and the truth queries use `RobotRuntime::trueBase()`.

A lookup by a name written in C++ starts with `require` and throws when the name is wrong (`robot.requireSensor<Camera>("wrist")`). A lookup by a name read from a file starts with `find` and returns null. A hot loop keeps the handle (`JointId`, `LinkRef`, `ResourceId`) and never searches by name.

## 🔗 See also

- [The robot](../../../doc/architecture/05-the-robot.md)
- [What a skill sees](../../../doc/architecture/06-what-a-skill-sees.md)
- [Resources](../../../doc/architecture/08-resources.md)
- [Teach pendant](../../../doc/concepts/04-teach-pendant.md)
