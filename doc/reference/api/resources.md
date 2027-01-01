# 🔒 Resources and faults

[⏫ API reference](README.md)

Headers: `RobotIK/Robot/Resources.hpp`, `RobotIK/Simulation/Faults/Faults.hpp`.

| `ResourceManager` | Does |
|-------------------|------|
| `requireAll({ names }, Access)` | The requirements on several resources, or on the members of a [group](../02-world-file.md#groups) |
| `require(name, Access)` | A `ResourceRequirement` for a `SkillSpec`. `Access::Exclusive` (default) or `Access::Shared` |
| `acquire(requirements)`, `findConflict(requirements)` | Reserve all or nothing; why not |
| `fail(name, cause)`, `restore(name, cause)`, `restoreAll(cause)` | Inject / clear a fault. `FaultCause::INJECTED` (default: scenario, operator, test) or `FaultCause::LINK` (the runtime, when the backend loses the link). Each cause ends on its own; `restoreAll` (a reset) leaves a lost link failed |
| `find(name)`, `name(id)`, `countResources()` | Lookup |
| `isAvailable(name or id)` | False while a fault of any cause holds |
| `hasFault(id, cause)` | True while a fault of this cause holds |
| `owner(id)`, `countUsers(id)` | Who holds a resource |

`FaultInjector` applies the `faults:` of the scenario (`at`, `rate`) at each step. You rarely need it directly.

A backend that is not healthy (`RobotBackend::health`) fails the resources of the actuators of its robot until it is healthy again and, for a real robot, until a person acknowledges (`RoboticCell::acknowledge`) (see [`RobotRuntime`](robot.md#-robotruntime-the-methods-you-use-most)). One motor in fault (`RobotIo::measureFault`) fails its own actuator only ([Backends](../../architecture/07-backends.md)).
