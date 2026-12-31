# 🏭 The cell, the mission and the simulation

[⏫ API reference](README.md)

The cell is the installation. A `Mission` borrows that cell for one job. Its controller reads beliefs and requests skills. On hardware the application owns both objects. Inside `Simulation`, the same mission works on a `SimulatedCell`, which provides physics and the true poses used by the judge.

## 🧭 Choose the layer

| You need to… | Use | Description |
|--------------|-----|-------------|
| Move one robot, with your own control loop | [`RobotScene`](robot.md#-get-a-robot-in-one-call) | A model and its setup |
| Move robots and objects together, with your own control loop | `SimulatedCell` | `CellDesc`: entities, devices, physics fidelity and assets |
| Run skills, a behavior tree or a plan on real robots | `Mission` | a `RoboticCell` with its drivers, and a `MissionSpec`: controller, perception, dialog |
| Test skills, a tree or a plan in a world | `Simulation::openWorld` | `CellDesc` or a path, optional `MissionSpec` and setup callback |
| Run a scenario and obtain an assertion verdict | `Simulation` | `Scenario`: a cell description, a mission specification and the conditions that judge the run |

The static factories create a private ECS world (the entities managed by Compages) and run without a window. If your application already owns a world, construct `SimulatedCell` or `Simulation` with that world. The world must outlive the object that uses it.

| Class | Header |
|-------|--------|
| `SimulatedCell` | `RobotIK/Simulation/Cell/SimulatedCell.hpp` |
| `RoboticCell` | `RobotIK/Robot/RoboticCell.hpp` |
| `Mission` | `RobotIK/Mission/Mission.hpp` (librobotik-autonomy) |
| `robotik::run`, `robotik::stepMission` | `RobotIK/Mission/Run.hpp` |
| `Simulation` | `RobotIK/Simulation/Package/Simulation.hpp` |

See [Four small programs, one per layer](../../tutorials/02-four-small-programs.md) for complete examples. For every method and its contract, run `make doc`, then open `doc/doxygen/html/index.html`.

## 🧭 `Mission`: what the robots do

| Method | Returns |
|--------|---------|
| `cell()` | `RoboticCell&`: the robots, their devices and their clock (the cell, in a simulation) |
| `skills()` | `SkillScheduler&` |
| `beliefs()` | `Beliefs&`: beliefs shared by the robots |
| `perception()`, `perception("left.wrist")` | `PerceptionPipeline&`: add the detectors of every camera, or those of one camera (before `start`) |
| `findDetections(camera)` | What this camera saw on its last picture, with the time of the picture; null before the first one |
| `useLogic(logic)` | A [`MissionLogic`](scenario-logic.md): C++ code that runs at each step, on real robots too |
| `requireContext(id)`, `requireContext()` | `RobotContext&` (the cell context plus the robot): the context passed to the skills of robot `id`; without id, the robot of a cell that has one (several robots: throws); an unknown id throws |
| `cellContext()` | `CellContext const&`: what the planner, the tree conditions, the observers and the skills of the cell read: the shared beliefs, the time, the robots (`robots`, read only) and the devices of the cell; it names no robot |
| `factory()` | `bt::NodeFactory&`: register custom tree nodes (include `RobotIK/Autonomy/Skills/SkillNodes.hpp`) |
| `spec()` | `MissionSpec const&` (controller, trajectories, perception, dialog, …) |
| `planning()` | `PlanningDomain&`: observers, bindings and questions ([The PDDL planner: reference](../06-pddl-planner.md)) |
| `knowledge()` | `Knowledge const*`: what the robot believes, as facts of the domain; null without a domain, or before `start()` |
| `diagnostics()` | `Diagnostics`: what an interface shows, read only: `agenda`, `attempts`, `planner`, `grafcet`, `tree`, `detection_camera`, `stalled_steps`. A pointer is null when the mission has no such part |
| `dialog()` | `MissionDialog&`: the conversation; bind its tools before `start()` |
| `start()` | Connects the cameras, registers standard skills and prepares the controller and dialog. The first update or goal starts it automatically. |

### 🎯 Goals and facts

| Method | Does |
|--------|------|
| `robotik::run(host, "(in red_cube box)", 60.0_s)` | Gives a goal and steps until its end: `Result<void>`, with the reason of a failure. After the limit it drops the goal, and returns once its skills have stopped. For a test or a program with one thing to do |
| `submit("(in red_cube box)")`, `submit(Goal, speaker)` | Gives a goal to the agenda and does not wait; returns a `Result<GoalId>`. A variable is [any object that fits](../../concepts/08-pddl-planner.md#-a-goal-that-names-no-object): `"(in ?cube box)"`; with `(now ...)`, [the one that is there](../../concepts/08-pddl-planner.md#-the-cup-that-is-on-table-2-which-object). A goal may be [written with types](../../concepts/08-pddl-planner.md#-goals-that-the-compiler-checks): `in(cube, box)`. Starts the mission if needed. Refused, with the reason, when the goal does not fit the domain, when a tree or a GRAFCET is in charge, or when too many goals wait |
| `goalState(id)` | `Waiting`, `Running`, `Asking`, `Reached`, `Failed` or `Cancelled` |
| `cancel(id)`, `cancel()` | Drops one goal or all of them, and cancels their skills at once, without waiting for the next decision |
| `stop()` | A person said stop: drops every goal and cancels every skill from the next step, also those that a program asked for. Only a skill with `cancellable = false` goes on, whoever asked for it ([Who may end a skill](../../architecture/09-skill-runs.md#-who-may-end-a-skill)). A safety stop is another circuit |
| `query("(in ?cube box)")` | `Result<std::vector<Match>>`: every choice of objects that fits now, `match.objects.at("cube")` |
| `choose("red_cube")` | The answer to "which one?", from an interface: the goal that waits is about this object |
| `evaluate("(tidy red_brick)")` | `Result<Truth>`: what the robot believes now. It reads the same text as `submit`: `"(on ?cup table1)"` asks if a cup is there |
| `learn({ "belongs", { "apple", "fruit_box" }, "Ada" })` | A person told a fact: it goes in the beliefs, and a goal that waited for it starts again. It may come before the first goal |
| `replan(cause)` | Drops the plan in progress and makes another one |

It is the only way to give a goal: the scenario, the dialog and a program use the same agenda ([How a mission decides](../../architecture/16-how-a-mission-decides.md)).

Use the following methods on `Simulation`.

| Method | Returns |
|--------|---------|
| `cell()` | `SimulatedCell&`: the robots, the objects, the physics and the truth |
| `faults()` | `FaultInjector&` |
| `story()` | `Story const*`: what the actors do, or null |
| `parameters()` | `ConfigNode const&`: the `parameters:` section of the scenario |
| `requireTrajectory(name, robot)` | A trajectory of the scenario, in the base frame of the robot |
| `observe()` | Copies the true positions of the props into the beliefs (a mock of the perception, for the RL overlay) |

`beliefFrame` is declared in `Mission.hpp`. The simulation queries below are in `Simulation.hpp`.

| Function | Returns |
|----------|---------|
| `beliefFrame(mission)` | The frame of the beliefs in the world: the estimated base for one robot, the world frame for several robots. A skill uses `toBase(context, point)` (`RobotIK/Autonomy/Context.hpp`) |
| `perceptionOf(simulation, "id")`, `perceptionSummary(simulation)` | Perception fidelity for one object (`truth`, `noisy_truth`, `sensed`), or a summary for the run report |
| `hasPerceptionMock(simulation)` | True when the simulator feeds the beliefs of one object or more |

## 🤖 A mission on real robots

A `Mission` needs a `RoboticCell` only: robots with their drivers (a `RobotBackend` each), no physics, no ECS world, no story. It is in librobotik-autonomy, so a program on the robot links librobotik-autonomy and librobotik-runtime, not librobotik-simulation (`make rt-witness` checks it). From `tests/Mission/TestMissionWithoutSimulation.cpp`:

```cpp
robotik::RoboticCell cell;
robotik::RobotRuntime& arm = cell.addRobot("arm", urdf);
arm.addActuator<robotik::JointGroup>("joints");
arm.connect(std::make_unique<ServoDriver>());   // the driver of the robot

robotik::MissionSpec spec;
spec.id = "bench";
robotik::require(cell.activate());                // all the robots start, or none
robotik::Mission mission(cell, spec);
robotik::SkillId const raise = mission.skills().add<robotik::MoveJointSkill>(
    { .name = "Raise", .resources = { cell.resources().require("joints") } },
    "revolute_joint", 0.5_rad);
mission.start();
robotik::run(mission, raise, 5.0_s);                       // SkillState::Succeeded
```

A person talks to the robot as in the simulator: the robot needs a `Microphone` and a `Speaker`, and the scenario a `dialog` (`MissionSpec::dialog`). A speech recognizer gives the words to the microphone with `Microphone::hear`; the dialog answers on the speaker, where a speech synthesizer reads them (`Speaker::takeSaid`).

## ⏱ Time and execution

Use `robotik::run(host, ...)` for a blocking call. Pass the application’s `Mission&` on hardware or the entire `Simulation&` in a world. This lets the simulator advance the physics, story, faults and checks together. `simulation.run(limit)` returns a scenario verdict.

One call makes the time pass. Which one depends on what the program holds:

| The program holds | One period | Until the end |
|-------------------|------------|---------------|
| A `RoboticCell`: motors and sensors, no decision | `cell.step(dt)` | Its own loop |
| A `Mission` on a cell: a robot at work | `robotik::stepMission(mission, dt)` | `robotik::run(mission, ...)` |
| A `Simulation`: a world, a story, a verdict | `simulation.step(dt)` | `robotik::run(simulation, ...)`, or `simulation.run(limit)` for the verdict |

| Method | Behaviour |
|--------|-----------|
| `robotik::run(host, skill, limit)` | Requests a registered `SkillId` and steps until it ends or the duration limit expires; returns its `SkillState` |
| `robotik::run(host, limit)` | Steps until the controller succeeds or fails (with goals: until none is left), or reaches the duration limit; returns the current `Status` |
| `status()` | The controller’s `robotik::Status` (`IDLE` before the first tick) |
| `seed()` | The seed for the current episode |
| `reset(Seed)`, `reset()` | Restarts the task and clears its beliefs. The driver, clock and physical state stay in place. |
| `update(dt)`, `afterStep()` | Update the decisions and scheduler before `cell.step(dt)`, then read the pictures, listen, and let the logic act. `robotik::stepMission(mission, dt)` performs this sequence and returns the cell status. |
| `pause()`, `resume()`, `stop()`, `suspend(on)` | [Four ways to hold the mission](../../architecture/16-how-a-mission-decides.md#-four-ways-to-hold-a-mission) |

The `robotik::run` overloads accept a step duration as the last argument, with a default of `0.01_s`. The limit is a duration from the current mission time. At the limit, a skill can still be `Waiting` or `Running`; the controller can still be `IDLE` or `RUNNING`. Reaching this limit does not cancel the skill or create a scenario verdict. A clock that does not move for 1000 steps ends the loop with `std::runtime_error`, so a loop never waits forever.

The cell supplies one clock for the mission, its contexts, its trees and its planner. By default, a `SimulatedClock` follows the physics. `cell.useClock(clock)` selects another clock; the caller owns it, and the cell resets it at the start of each episode. For hardware, the decision tick uses the time measured since the previous tick. A clock that does not advance skips the controller and scheduler tick; `diagnostics().stalled_steps` counts these steps.

| Method on `Simulation` | Behaviour |
|------------------------|-----------|
| `mission()`, `cell()` | Access to the owned mission or its cell |
| `step(dt)`, `reset(seed)`, `reset()` | Advances and evaluates the scenario, or starts a new episode |
| `finished()`, `outcome()` | Whether the run has ended, and why (`ControllerSucceeded`, `Timeout`, `StopCondition`, …) |
| `evaluate("(inside a b)")` | `Evaluation`: a one-off question in condition notation; value, verdict and whether the answer is known; an invalid condition gives a diagnostic in `detail` |
| `checks()`, `passed()` | The assertion verdicts and the overall verdict |
| `ended`, `assertionChanged` | Signals emitted when the run ends or an assertion changes colour |

## 📏 Measures on the mission

| Method | Returns |
|--------|---------|
| `requireQuery("skill_succeeded", { "Pick" })` | `std::optional<double>`: a query of the mission by name and arguments, without parsing a condition string. `Simulation` also answers the queries of its story and of its cell (the truth) |
| `metrics()` | `time`, `controller.success`, the motion and planner counters; Simulation adds the plugin metrics |
| `measure(table)` | Fills a `Metrics` table with the same values; a caller that measures at each step keeps the table, so its strings are not allocated again |
| `vocabulary()` | The metrics and the queries a condition may use: compile a condition once with `robotik::compileCondition("(inside a b)", simulation.vocabulary())`, then evaluate it with `robotik::evaluate(condition, mission.metrics())` |
| `requireTrajectory("name")`, `requireTrajectory("name", robot)` | On `Simulation` a trajectory of the scenario; the poses of a cartesian one are moved into the base frame of the robot ([Waypoints and trajectories](../../concepts/05-waypoints-and-trajectories.md)) |

## 🏭 `SimulatedCell`: what exists

A cell owns one [`RobotRuntime`](robot.md) per robot. `robot()` gives the interface used by skills; `runtime()` gives access to the backend and writable measurements. From a const cell, both interfaces are read only.

A `SimulatedCell` is a `RoboticCell` (`RobotIK/Robot/RoboticCell.hpp`) with a simulated world on top. The runtime cell coordinates the robots, their shared resources, the devices of the cell, the clock and the order of a step. Every robot sends its commands, the shared physics moves once, then every robot reads its measures and its sensors. The cell adds the objects, the 3D scene, the grasps, the contacts and the truth. The methods of the first table below come from `RoboticCell`. A program on real robots builds a `RoboticCell` alone, with `addRobot(id, urdf)`, a backend per robot, `activate()` and `step(dt)`.

| Method | Returns |
|--------|---------|
| `requireRobot(id)`, `findRobot(id)`, `robots()` | A robot by its entity id (throws, or null for an id read in a file), or all robots in file order (`Robot const*`), as seen by their skills: joints, read-only sensors, actuators, kinematics |
| `robot()` | The robot of a cell that has one; with several robots it throws: no robot is implicit |
| `requireRuntime(id)`, `findRuntime(id)`, `runtime()`, `runtimes()` | The corresponding `RobotRuntime` objects: true base pose, backend, entities, and writable sensors; access is read-only from a const mission |
| `robot.requireSensor<T>(name)`, `robot.requireActuator<T>(name)` | A device of a robot named in C++ (throws when missing); `findSensor` / `findActuator` for a name read in a file (null) |
| `connect()` | Builds the default shared physics once if no backend was connected, then activates the robots (no device may be added after it); call once before stepping a directly constructed cell |
| `step(dt)`, `reset(seed)` | Advances the physical world, or starts a new episode; use the owning simulation when present |
| `mount(child, carrier, link, offset)`, `findCarrier(child)` | Fixes a robot on a link of another before `activate` (world `attach:` of a robot does it): after each step its base follows that link ([A robot on a robot](../02-world-file.md#-a-robot-on-a-robot)); or the carrier of a robot, null when it stands alone |
| `resources()` | The `ResourceManager` shared by all robots of the cell |
| `physicsOptions()` | Physics options applied after `ScenarioLogic::setup`. Set them there: floating base, gravity compensation, time step, `armature`, `damping`, and `exact_inertia`. The world still supplies its bodies and floor |
| `worldFrame()` | The entity for the world frame, with the z-axis pointing up. Attach objects fixed in the world here; a floating robot’s root moves |
| `devices()` | The `RobotRuntime` of the devices fixed to the cell (world file `cell:`): a robot without joints, with the id `cell`, not in `robots()`. Its resources are `cell.<device>`: `devices().robot().requireSensor<Camera>("top_camera")` |
| `desc()` | `CellDesc const&` (entities, physics fidelity, assets) |
| `time()`, `useClock(clock)` | Elapsed time (the time of the mission), or selection of another clock |

## 🌍 Ground truth (on the cell)

Use ground truth for metrics, assertions and RL rewards. Skills and planner observers read beliefs through `RobotContext`; they cannot access the cell. See [Truth and belief](../../architecture/10-truth-and-belief.md).

The pose methods below return poses in the world frame, with the z-axis pointing up. `requirePose` reads the current truth, and `requireDescribedPose` reads the nominal layout before randomization.

| Method | Returns |
|--------|---------|
| `requirePose("id")`, `requirePose("id.link")` | The current true pose of an entity or frame; an unknown name throws |
| `requireQuery("inside", { "a", "b" })` | `std::optional<double>`: the current answer, or `std::nullopt` when unavailable; invalid names or arguments throw |
| `addQuery({ name, min_args, max_args, answer })` | Registers a plugin query for use in conditions |
| `held(gripper)` | The entity a gripper holds |
| `entity("id")` | The Compages ECS entity, or an empty handle; find it by id at each use |
| `decorate(Shape)` | Adds an object for display only; it has no collisions and assertions cannot refer to it |
| `requireDescribedPose("id")` | The entity’s pose as specified in the world file |

## 🧳 Opening and owning a world

Each factory returns a [Result](result.md) that holds a `std::unique_ptr`.
Move the pointer to transfer ownership. The address of the robot or mission
stays the same. References to its parts expire when the owner is destroyed.
If you pass a `ScenarioLogic*`, keep it alive until then.

| Start with | What you own | Call once per tick |
|---|---|---|
| `RobotScene::open(model)` | A robot with its driver, scene and world | `arm->step(dt)` |
| `SimulatedCell::open(desc)` | A cell with its world and shared physics | `cell->step(dt)` |
| `Simulation::openRobot(name)` or `openWorld(path)` | A simulation with its cell and mission | `simulation->step(dt)` |
| `Simulation::openPlugin(path)` | A scenario run with its world and plugin | `simulation->step(dt)` |

Only step the outer object. Stepping its cell too advances the same robots twice.
On shutdown the simulation stops the plugin and detaches its callbacks. A plugin that fails during the run ends it: `outcome()` is `PluginFailed`, `error()` says why, and `passed()` is false.
It destroys the mission before unloading the library and releasing the world.


```mermaid
classDiagram
    Simulation *-- SimulatedCell
    Simulation *-- Mission
    Simulation *-- Scenario
    Simulation *-- "0..1" PluginSession
    SimulatedCell --|> RoboticCell
    Mission --> RoboticCell : borrows
    Scenario *-- MissionSpec
```

### 🔌 Startup and reset

The simulation validates the scenario and constructs the cell before the mission.
It calls the plugin setup while skills, camera sources and drivers can still
be configured. It then activates the cell (the physics is built there) and starts the mission. Finally it
builds the story and resets the world for the first episode.

Use `simulation.reset(seed)` to restart the whole episode. It resets the task,
faults, resources, physics, initial beliefs, actors, plugin counters and verdict.
Use `mission.reset()` to restart just the task. The cell must outlive the mission.
Finish active commands before changing jobs on a real cell.

## 🧳 A world without a scenario file

```cpp
#include "RobotIK/Autonomy/Skills/ObjectSkills.hpp"
#include "RobotIK/Mission/Run.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

auto simulation = robotik::require(robotik::Simulation::openWorld(
    std::move(cell), std::move(spec), [](robotik::Mission& job)
    {
        robotik::addGripperSkills(job.skills(), job.cell().robot());
    }));
auto& mission = simulation->mission();
auto const result = robotik::run(*simulation, "(sorted apple)", robotik::Seconds(60.0));
```

The example assumes a configured planning domain and matching actions.
See [05-LearnFact.cpp](../../../examples/05-LearnFact.cpp) for the full program.
Use `Simulation::openRobot(name)` for a single robot. For a custom
[ScenarioLogic](scenario-logic.md), pass a `Scenario` and a pointer to the logic
to `Simulation::open`. Use `setup(Mission&)` for portable behavior or
`setup(Simulation&)` when the world itself needs configuring.

## 🎬 `Simulation`

`Simulation` runs a scenario without a window and owns its mission and world. With `openPlugin`, it also manages the plugin library and its scenario logic. Build the package with `make robotik_hello_world` before running this example.

```cpp
#include "RobotIK/Simulation/Package/Simulation.hpp"

// Find the plugin package from the scenario path and load its scenario logic.
// Inside a function that returns a robotik::Result, from the repository root.
ROBOTIK_TRY_LET(opened, robotik::Simulation::openPlugin(
    "build/linux-gcc-debug/lib/robotik/plugins/HelloWorld/scenarios/reach.scenario.yaml"));
while (!opened->finished())
{
    opened->step(robotik::Seconds(0.01));
}
bool const passed = opened->passed();
```

| Member | Behaviour |
|--------|-----------|
| `open(scenario, logic)`, `open(file, logic)` | Creates a simulation from a scenario object or file, with scenario logic supplied and owned by the caller |
| `openPlugin(file, setup)` | Finds the package containing the file, loads its library, creates its scenario logic, builds the simulation, and starts the plugin |
| `step(dt)` | Steps the simulation unless the plugin controls the clock, then calls the plugin’s update method |
| `plugin()`, `world()` | Returns the `PluginSession` (null when created with `open`), or the world |

`Simulation::PluginSetup` has two fields:

- `plugins` adds a folder to the package search path, for example in tests.
- `scenario` supplies a function to load the scenario with the package’s asset packs. Experiment cases use it to apply overrides. If no function is supplied, `openPlugin` reads the file directly.

Destruction follows the order required by the plugin. First, the simulation is destroyed. Then, the plugin frees its scenario logic and closes its library. The world is destroyed last. Each instance manages its own plugin session.
