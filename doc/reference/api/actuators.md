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
