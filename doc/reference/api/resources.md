# 🔒 Resources and faults

[⏫ API reference](README.md)

Headers: `RobotIK/Robot/Resources.hpp`, `RobotIK/Simulation/Faults/Faults.hpp`.

| `ResourceManager` | Does |
|-------------------|------|
| `require(name, Access)` | A `ResourceRequirement` for a `SkillSpec`. `Access::Exclusive` (default) or `Access::Shared` |
| `acquire(requirements)`, `findConflict(requirements)` | Reserve all or nothing; why not |
| `fail(name)`, `restore(name)`, `restoreAll()` | Inject / clear a fault by hand |
| `find(name)`, `getName(id)`, `countResources()` | Lookup |
| `isAvailable(name or id)` | False while in fault |
| `getOwner(id)`, `countUsers(id)` | Who holds a resource |

`FaultInjector` applies the `faults:` of the scenario (`at`, `rate`) at each step. You rarely need it directly.

A backend that is not healthy (`RobotBackend::getHealth`) fails the resources of the actuators of its robot until it is healthy again (see [`RobotRuntime`](robot.md#-robotruntime-the-methods-you-use-most)).
