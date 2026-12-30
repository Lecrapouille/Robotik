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
| `StandaloneMission::openRobot`, `openWorld`, `open` | `Simulation::openRobot`, `Simulation::openWorld(path)`, `Simulation::openWorld(desc)` |
| `StandaloneSimulation::open`, `openPlugin` | The same factories on `Simulation` |
| `robot.getJoints()`, `joints.getPosition(id)` | `robot.joints()`, `joints.position(id)` |
| `Skill::getNeeds`, `RobotBackend::getHealth` | Override `needs` and `health` |
| `PlanExecutor::getProbe` | `probeResult`. The action `probe` still starts the request. |

Change both cell names together. A global replacement in two passes can
turn a driver cell into a simulated cell by mistake. Use a `Mission&` to
configure skills common to both. Its `cell()` exposes the clock, robots,
fixed devices and shared resources. Only the simulated type has truth queries.

The factories return a result that holds a unique pointer. After `require`,
use `arm->robot()`, `cell->robot()`, `simulation->mission().skills()` or
`simulation->mission()`. Drop the old call used to unwrap the object.
Pass `*simulation` to a function that borrows a simulation and
`std::move(simulation)` to transfer ownership to a learning environment.

See [the lifetime rules](../reference/api/robotic-cell.md#-opening-and-owning-a-world)
and [the complete examples](../../examples/README.md).


## 🔄 One mission on both targets

Rebuild C++ plugins with the updated headers. Scenario YAML keeps its keys.

| Previous C++ API | Current API |
|---|---|
| `SimulatedMission` | `simulation.mission()` returns a `Mission&` |
| `SimulatedMissionSpec` | `Scenario::mission` holds a `MissionSpec`. Story, faults, random faults and parameters are fields of `Scenario`. |
| `SimulationEnvironment(cell, spec, parts, timing)` | `SimulationEnvironment(std::move(scenario), parts, timing)` keeps the scenario faults and parameters. |
| `mission.step(dt)` on hardware | Activate the cell once. Call `mission.update(dt)`, `cell.step(dt)`, then `mission.afterStep()` on success, or use `robotik::stepMission(mission, dt)`. |
| `mission.step(dt)` in a world | `simulation.step(dt)` |
| `mission.run(goal, limit)` | Include `RobotIK/Mission/Run.hpp` and use `robotik::run(mission, goal, limit)` or `robotik::run(simulation, goal, limit)`. |
| `mission.reset(seed)` to rewind physics | `simulation.reset(seed)`. A task reset leaves the cell clock alone. |
| `mission.story()`, `mission.faults()`, truth queries | `simulation.story()`, `simulation.faults()`, `simulation.requireQuery(...)` |

Use `setup(Mission&)` to share a skill or planner with hardware. For world
configuration use `setup(Simulation&)`. The default implementation delegates
to the mission overload. Episode callbacks receive the simulation.
