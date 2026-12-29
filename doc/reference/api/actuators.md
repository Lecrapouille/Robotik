# 🦾 Actuators

[⏫ API reference](README.md)

Header: `RobotIK/Robot/Actuators.hpp`. Declared in the world file; each one is also a resource.

```cpp
auto* group = p_cell.robot().getActuators().findFirst<robotik::JointGroup>();
```

| Class | YAML `type` | Main methods |
|-------|-------------|--------------|
| `JointGroup` | `joint_group` | `moveTo(span<double>)`, `hasReached(tol)`, `hold()`, `getJoints()`, `hasJoint(id)` |
| `Motor` | `motor` | `moveTo(Radians)`, `spin(AngularVelocity)`, `push(Torque)`, `stop()`, `getPosition()` |
| `VacuumGripper` | `vacuum` | `setSuction(bool)`, `isHolding()`, `setLabel(name)`, `getLabel()`, `getTip(robot)` (see `demos/PickAndPlace`) |
| `Speaker` | `speaker` | `say(id, text, to, now)`, `isSpeaking(now)` |

A program adds one with `RobotRuntime::addActuator<T>(name, …)`; a skill only finds and commands them.

A program can also describe them as data, as a world file does. `RobotSetup` ([RobotSetup.hpp](../../../include/RobotIK/Robot/RobotSetup.hpp)) holds the posture at the start, the acceleration of the joints and one `ActuatorDesc` per actuator; `configure(robot, setup)` applies it. It checks everything first (`checkSetup`): a setup that does not fit the robot gives a `Result` with the reason, and changes nothing. Each kind of actuator has its own fields (`ActuatorDesc::Motor` has a joint, `ActuatorDesc::Speaker` has none). The simulator and the header that `robotik-gen` writes both call this function, so a robot has the same actuators in the two cases.
