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
| `SimulationEnvironment(cell, spec, parts, timing)` | `SimulationEnvironment::open(std::move(scenario), parts, timing)` returns a `Result` and keeps the scenario faults and parameters. |
| `mission.step(dt)` on hardware | Activate the cell once. Call `mission.update(dt)`, `cell.step(dt)`, then `mission.afterStep()` on success, or use `robotik::stepMission(mission, dt)`. |
| `mission.step(dt)` in a world | `simulation.step(dt)` |
| `mission.run(goal, limit)` | Include `RobotIK/Mission/Run.hpp` and use `robotik::run(mission, goal, limit)` or `robotik::run(simulation, goal, limit)`. |
| `mission.reset(seed)` to rewind physics | `simulation.reset(seed)`. A task reset leaves the cell clock alone. |
| `mission.story()`, `mission.faults()`, truth queries | `simulation.story()`, `simulation.faults()`, `simulation.requireQuery(...)` |

Use `setup(Mission&)` to share a skill or planner with hardware. For world
configuration use `setup(Simulation&)`. The default implementation delegates
to the mission overload. Episode callbacks receive the simulation.

## 🔑 Start, errors and rights

| Previous C++ API | Current API |
|---|---|
| `cell.activate()`, `runtime.activate()` (no result) | They return a `Result<void>`: write `robotik::require(cell.activate())`, or read the error. A cell starts all its robots or none. |
| `simulated_cell.connect()` | `simulated_cell.activate()` |
| `RobotScene::open(model)`, then `addSensor` | Add the devices in `Setup::devices`: the robot that `open` returns is active. |
| `RobotScene scene(world, runtime)`, then `scene.step(dt)` | Call `runtime.activate()` first. |
| `ScenarioHooks` | `ScenarioLogic`, or `MissionLogic` for code that also runs on hardware |
| `std::unique_ptr<Skill>` returned by a skill maker | It still works. A maker of both kinds returns `std::unique_ptr<SkillBase>`. |
| `WriterScope(resources, id)` | `WriterScope(lease)` |
| `session.prepare(file) != PluginPrepare::Ready`, `session.error()` | `session.prepare(file)` returns a `Result<void>`. |
| `session.attach`, `start`, `afterStep`, `stop`, `detach` | `simulation.plug(session)` once, then `simulation.step(dt)` |
| `simulation.advancePhysics(dt)` in a plugin that owns the clock | `simulation.step(dt)` |
| `ExternalSession session(simulation, step)` | `ExternalSession::open(simulation)`. The simulation runs its plugin itself. |
| `ScenarioEnvironment::open(opened, spec)` | `openScenarioEnvironment(opened, task)`. The periods are in `task.timing`. |
| `perception().detections()` with several cameras | `mission.findDetections(camera)` |
| `demos/common/YoloxDetector.hpp` (`vision::`), `PolicyRuntime.hpp` (`policy_support::`) | `onnx/YoloxDetector.hpp`, `onnx/PolicyRuntime.hpp` (`robotik::onnx::`), with `$(eval $(ROBOTIK_ONNX))` in the `.mk` |
| `demo_motion::servo`, `minimumJerk`, `inBase` | `robotik::servoTool`, `robotik::minimumJerk` (`Robot/Motion/Servo.hpp`), `robotik::toBaseVelocity` (`Common/Math.hpp`) |
