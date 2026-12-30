# 🔧 Migrate a C++ application to the cell API

[⏫ Guides](../README.md)

Rebuild the host and all C++ plugins together. The public headers, virtual
methods and class layouts changed. The C function names stay the same.

| Previous C++ name | Use now |
|---|---|
| `RobotTeam` | `RoboticCell` from `RobotIK/Robot/RoboticCell.hpp` |
| `RoboticCell` from the simulation library | `SimulatedCell` from `RobotIK/Simulation/Cell/SimulatedCell.hpp` |
| `mission.team()` | `mission.cell()` |
| `context.team` | `context.robots` (read-only span) |
| `findTeammate(context, id)`, `requireTeammate(context, id)` | `findRobot(context, id)`, `requireRobot(context, id)` |
| `StandaloneRobot::open` | `RobotScene::open` |
| `StandaloneCell::open` | `SimulatedCell::open` |
| `StandaloneMission::openRobot`, `openWorld`, `open` | The same factories on `SimulatedMission` |
| `StandaloneSimulation::open`, `openPlugin` | The same factories on `Simulation` |
| `robot.getJoints()`, `joints.getPosition(id)` | `robot.joints()`, `joints.position(id)` |
| `Skill::getNeeds`, `RobotBackend::getHealth` | Override `needs` and `health` |
| `PlanExecutor::getProbe` | `probeResult`. The action `probe` still starts the request. |

Change both cell names together. A global replacement in two passes can
turn a driver cell into a simulated cell by mistake. Use a `Mission&` to
configure skills common to both. Its `cell()` exposes the clock, robots,
fixed devices and shared resources. Only the simulated type has truth queries.

The factories return a result that holds a unique pointer. After `require`,
use `arm->robot()`, `cell->robot()`, `mission->skills()` or
`simulation->mission()`. Drop the old call used to unwrap the object.
Pass `*simulation` to a function that borrows a simulation and
`std::move(simulation)` to transfer ownership to a learning environment.

See [the lifetime rules](../reference/api/robotic-cell.md#-opening-and-owning-a-world)
and [the complete examples](../../examples/README.md).
