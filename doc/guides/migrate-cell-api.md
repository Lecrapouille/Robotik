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
and [the complete examples](../examples/README.md).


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
configuration use `setup(Simulation&)`. Both are called. Episode callbacks receive the simulation.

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

## 🧭 One cycle, one reset

| Previous C++ API | Current API |
|---|---|
| `resources.acquire(needs, owner)` | `resources.acquire(needs)`: the manager numbers the lease. `skills.holder(resource)` says which skill holds a resource. |
| A command after `acquire(needs)`, without a scope | Open a `WriterScope(lease)` around the commands: a lease without a scope gives no right. |
| `ANONYMOUS`, `SAFETY` | Removed. `NO_OWNER` means that nobody holds the resource. |
| `simulated_cell.step(dt)` that throws for a bad period | It answers `INVALID_PERIOD`, or `NOT_ACTIVE` after a `deactivate()`, as every cell. |
| `cell.runtime().step(dt)` | `cell.step(dt)`. A robot of a cell alone answers `IN_CELL`. |
| `setup(Simulation&)` that hides `setup(Mission&)` | Both are called, the mission first. Do not call one from the other. The same for `reset`. |
| A clock that stops during `robotik::run` | The loop throws `std::runtime_error` after 1000 steps without a move. |
| `mission.stopController()`, `mission.controllerStopped()` | `simulation.finished()` |
| `simulation.isDialogDone()` | `simulation.outcome() == Simulation::Outcome::DialogDone` |

## 🧮 Typed joint handles

Rebuild the applications and the plugins: the size of `JointHandle` and of `JointSet` changed.

| Previous C++ API | Current API |
|---|---|
| `handle.id` | `handle.id()` |
| `Revolute{ id }`, `Prismatic{ id }` | `joints.requireRevolute(id)`, `joints.requirePrismatic(id)`: they check the kind of the joint |
| `p_io.measureJoint(Revolute{ id }, Radians(q), AngularVelocity(v))` in a loop | `p_io.measureJoint(id, q, v)`, in the unit of the joint |
| A handle used on another robot, or never filled | `std::logic_error`. Find the joint on each robot. |
| `posture.angles["joint2"] = 0.3_rad` | `posture.set("joint2", 0.3_rad)`. The two tables still exist. |
| An angle for a joint that slides, in `requireFramePose` or `inverseKinematics` | `std::invalid_argument`. It was read as metres. |
| `JointSet::add`, `control`, `range`, `fitToRange`, `guards`, `arbiter` | Private. A program uses `limits(handle)` and a `RobotSetup`. |
| `JointSet::bias`, `JointSet::inertia` | Removed |

## 🔌 Drivers and the start of a real robot

| Previous behavior | Current behavior |
|---|---|
| A backend without physics was treated as the simulators in some places | It is a real robot, unless `isSimulated()` returns `true` |
| `read` could measure some joints only | At the start, a real robot is refused if a joint is not measured |
| `activate(io)` was the first call that used the hardware | `identity()` and `read(io)` come before, without power: open the bus in `attach` |
| `reset()`, `hold(posture)`, `placeJoint()`, `setStartPose()` on a real robot that is active | `std::logic_error`. Ask for a move |
| A lost link that came back gave the actuators back | A person agrees: `cell.acknowledge()` |
| `identity()` was asked at the start only | It is asked again by `acknowledge()`: read the hardware each time |
| `write` was called at each period | `standBy` is called in its place while there is no target to send: after a lost link without a valid position, or with another machine. By default it does nothing: the drive needs a watchdog |
| A failed `JointGroup` went on to its goal, and held a free joint | It holds where it is, and a free joint stays free |
| `ThreadedBackend` went on to a position when the mission was stuck | The joint holds where it is after `Settings::patience` |
| The drives kept their power when the program ended without `deactivate()` | The destructor of the runtime stops them |
| `secure()`, `write(dt)`, `read(dt)`, `sense()`, `move(dt)` of `RobotRuntime` | Private. Call `step(dt)`, or `RoboticCell::step(dt)` for several robots |
| `mover.prepare(joints, ids)` returned nothing | A `Result`: an unknown joint is refused |

## 🎚 One way to command a joint

`robotik::Axis` is the object that commands one joint. The same commands were also in `Motor` and, with a typed handle, in `JointSet`: they are removed.

| Previous C++ API | Current API |
|---|---|
| `motor.moveTo(angle)`, `spin`, `push`, `position()`, `velocity()`, `effort()` | `motor.axis().moveTo(angle)`, and so on. `motor.stop()` stays. |
| `joints.moveTo(handle, position)`, `hasReached(handle, error)`, `spin`, `push`, `follow`, `hold(handle)`, `release(handle)` | `robotik::Axis(joints, handle).moveTo(position)`, and so on, or keep the axis that `robotik::axis<robotik::Radians>(joints, "name")` or the generated class gives. The functions with an index stay, for a loop over the joints. |
| `runtime.measureJoint(...)` | A driver calls `RobotIo::measureJoint` in `read`. |
| `runtime.measureHolding(...)`, `setId(...)`, `toolMount()`, `placeOnCarrier(...)` | Private: the cell and the simulation call them. The name of a robot is the one given to `cell.addRobot(name, ...)`. |
| `line.setGoal(pose)` after `line.plan(...)` (`MoveLinearSkill`) | Call `plan` again, or let the planner of the mission do it on a real robot. Otherwise the run fails with `not_planned` in place of a long calculation in a step. |
| `group.moveTo(targets)`, `hasReached()`, `hold()` (`JointGroup`) | A loop on `group.joints()` with `joints.moveTo(id, target)`. The group says which joints a skill reserves, and commands nothing. |
| `cell.findRobot(id)` to command a robot | `cell.findRuntime(id)->robot()`. `findRobot` answers a robot to read. |
| `cell.physics()`, `cell.findCarrier(robot)`, `cell.setStartOfDay(hour)` | Not public on a `RoboticCell`: the simulated cell uses them. The physics of a robot: `runtime.physics()`. The hour: `clock:` in the scenario file. |
| `robot.requireFramePose(link, posture.named())` | `view.poseAt(view.link3(), posture)`, without an allocation. |

## 🧹 Fewer words in a small program

| Previous C++ API | Current API |
|---|---|
| `if (scene->run(4.0_s) != RobotRuntime::StepStatus::OK)` | `robotik::require(scene->run(4.0_s));`. `run` of a `RobotScene` answers a `Result<void>` that says why the robot stopped. `step` keeps its status: it is for a control loop. |
| `if (!player.play(robot, path, false)) player.error()` | `robotik::require(player.play(robot, path));`. `play` and `goTo` answer a `Result<void>`, and `loop` is false by default. |
| `RobotScene::open(robots::arm6::MODEL, setup)`, then `robots::arm6::view(...)` | `robotik::simulate<robots::arm6::View>(setup)` |
| `robot.inverseKinematics(robot.tool(), pose, seed.named())`, then `postureOf` | `arm.postureAt(arm.tool(), pose, seed)` |
| `std::abs(a.x - b.x) < 1e-9 && ...` | `robotik::isNear(a, b, 0.001_m)`; for two orientations, `robotik::angleBetween` |
| `MotionMeter`, `runtime.motionMeter()` | `MotionMonitor`, `runtime.motionMonitor()` |
| `#include "robots/Arm6.hpp"` | `#include "generated/robots/Arm6.hpp"`, and the same prefix in `GENERATED_HEADERS` and `ROBOTIK_GENERATE` |
