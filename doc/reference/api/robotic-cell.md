# 🏭 The cell, the mission and the simulation

[⏫ API reference](README.md)

A `RoboticCell` contains the robots, the objects and their shared physics. It gives access to ground truth: where objects really are and what the grippers hold. A `Mission` owns a cell and runs the robot decisions: skills, a controller and beliefs about the world. A `Simulation` owns a mission and evaluates a scenario: assertions, time limit and stop conditions.

## 🧭 Choose the layer

| You need to… | Use | Description |
|--------------|-----|-------------|
| Move one robot, with your own control loop | [`StandaloneRobot`](robot.md#-get-a-robot-in-one-call) | A model and its setup |
| Move robots and objects together, with your own control loop | `StandaloneCell` | `CellDesc`: entities, devices, physics fidelity and assets |
| Run skills, a behavior tree or a plan | `StandaloneMission` | `CellDesc` and `MissionSpec`: controller, perception, faults, story and parameters |
| Run a scenario and obtain an assertion verdict | `StandaloneSimulation` | `Scenario`: a cell description, a mission specification and the conditions that judge the run |

The standalone classes create a private ECS world (the entities managed by Compages) and run without a window. If your application already owns a world, construct `RoboticCell`, `Mission` or `Simulation` with that world. The world must outlive the object that uses it.

| Class | Header |
|-------|--------|
| `RoboticCell`, `StandaloneCell` | `RobotIK/Cell/RoboticCell.hpp`, `RobotIK/Cell/StandaloneCell.hpp` |
| `Mission`, `StandaloneMission` | `RobotIK/Mission/Mission.hpp`, `RobotIK/Mission/StandaloneMission.hpp` |
| `Simulation`, `StandaloneSimulation` | `RobotIK/Package/Simulation.hpp`, `RobotIK/Package/StandaloneSimulation.hpp` |

See [Four programs, one per layer](../../tutorials/02-three-programs.md) for complete examples. For every method and its contract, run `make doc`, then open `doc/doxygen/html/index.html`.

## 🧭 `Mission`: what the robots do

| Method | Returns |
|--------|---------|
| `cell()` | `RoboticCell&`: the robots, the objects, the physics and the truth |
| `skills()` | `SkillScheduler&` |
| `getBeliefs()` | `Beliefs&`: beliefs shared by the robots |
| `perception()` | `PerceptionPipeline&`: add detectors here |
| `faults()` | `FaultInjector&` |
| `requireContext(id)`, `requireContext()` | `RobotContext&` (the cell context plus the robot): the context passed to the skills of robot `id`; without id, the robot of a cell that has one (several robots: throws); an unknown id throws |
| `getCellContext()` | `CellContext const&`: what the planner, the tree conditions, the observers and the skills of the cell read: the shared beliefs, the time, the robots (`team`, read only) and the devices of the cell; it names no robot |
| `getDetectionCamera()` | `Camera const*`: the camera whose frame gave the last detections (a robot's or the cell's), or null |
| `factory()` | `bt::NodeFactory&`: register custom tree nodes (include `RobotIK/Autonomy/Skills/SkillNodes.hpp`) |
| `getSpec()` | `MissionSpec const&` (controller, trajectories, parameters, …) |
| `planning()` | `PlanningDomain&`: observers and bindings for the PDDL planner ([The PDDL planner: reference](../pddl-planner.md)) |
| `planner()` | `PlanExecutor*`: the planner controller, or null |

Some questions about a mission are free functions in the same header, because they only read the public parts of the mission:

| Function | Returns |
|----------|---------|
| `beliefFrame(mission)` | The frame of the beliefs in the world: the estimated base for one robot, the world frame for several robots. A skill uses `toBase(context, point)` (`RobotIK/Autonomy/Context.hpp`) |
| `perceptionOf(mission, "id")`, `perceptionSummary(mission)` | Perception fidelity for one object (`truth`, `noisy_truth`, `sensed`), or a summary for the run report |
| `hasOracle(mission)` | True when the simulator feeds the beliefs of one object or more |

## ⏱ Time and execution

These methods belong to `Mission`. A mission has no scenario time limit or assertion verdict. Use `Simulation::step` to evaluate those conditions as the mission advances. With a plugin, use `StandaloneSimulation::step` so that the plugin also receives its update.

| Method | Behaviour |
|--------|-----------|
| `run(skill, limit)` | Requests a registered `SkillId` and steps until it ends or the duration limit expires; returns its `SkillState` |
| `run(limit)` | Steps until the controller succeeds, fails, or reaches the duration limit; returns the current `Status` |
| `achieve(PlannerSpec)` | Installs the planner for a goal; call `step` or `run` to execute it. Throws if the planner setup is inconsistent or a behavior tree is configured |
| `status()` | The controller’s `robotik::Status` (`IDLE` before the first tick) |
| `seed()` | The seed for the current episode |
| `reset(Seed)`, `reset()` | Starts a new episode; uses `MissionSpec::seed` when no seed is supplied |
| `step(Seconds dt)` | Advances the mission by one step (see [One simulation step](../../architecture/03-one-step.md#-the-order-inside-one-step)) |
| `stopController()` | Stops ticking the tree or planner until reset; the scheduler, physics and scenario logic continue |

Both `run` overloads accept a step duration as the last argument, with a default of `0.01_s`. The limit is a duration from the current mission time. At the limit, a skill can still be `Waiting` or `Running`; the controller can still be `IDLE` or `RUNNING`. Reaching this limit does not cancel the skill or create a scenario verdict.

The cell supplies one clock for the mission, its contexts, its trees and its planner. By default, a `SimulatedClock` follows the physics. `cell.useClock(clock)` selects another clock; the caller owns it, and the cell resets it at the start of each episode. For hardware, the decision tick uses the time measured since the previous tick. A clock that does not advance skips the controller and scheduler tick; `stalledSteps()` counts these steps.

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
| `requireQuery("skill_succeeded", { "Pick" })` | `std::optional<double>`: a mission or cell query, by name and arguments, without parsing a condition string |
| `metrics()` | `time`, `controller.success`, the planner counters and the plugin metrics |
| `vocabulary()` | The metrics and the queries a condition may use: compile a condition once with `robotik::compileCondition("(inside a b)", mission.vocabulary())`, then evaluate it with `robotik::evaluate(condition, mission.metrics())` |
| `requireTrajectory("name")`, `requireTrajectory("name", robot)` | A trajectory of the scenario; the poses of a cartesian one are moved into the base frame of the robot ([Waypoints and trajectories](../../concepts/07-waypoints-and-trajectories.md)) |

## 🏭 `RoboticCell`: what exists

A cell owns one [`RobotRuntime`](robot.md) per robot. `robot()` gives the interface used by skills; `runtime()` gives access to the backend and writable measurements. From a const cell, both interfaces are read only.

A `RoboticCell` is a `RobotTeam` (`RobotIK/Robot/RobotTeam.hpp`) with a simulated world on top. The team is the part that also exists on real robots: the robots, their shared resources, the devices of the cell, the clock and the order of a step. Every robot sends its commands, the shared physics moves once, then every robot reads its measures and its sensors. The cell adds the objects, the 3D scene, the grasps, the contacts and the truth. The methods of the first table below come from the team. A program on real robots builds a `RobotTeam` alone, with `addRobot(id, urdf)`, a backend per robot, `activate()` and `step(dt)`.

| Method | Returns |
|--------|---------|
| `requireRobot(id)`, `findRobot(id)`, `robots()` | A robot by its entity id (throws, or null for an id read in a file), or all robots in file order (`Robot const*`), as seen by their skills: joints, read-only sensors, actuators, kinematics |
| `robot()` | The robot of a cell that has one; with several robots it throws: no robot is implicit |
| `requireRuntime(id)`, `findRuntime(id)`, `runtime()`, `runtimes()` | The corresponding `RobotRuntime` objects: true base pose, backend, entities, and writable sensors; access is read-only from a const mission |
| `robot.requireSensor<T>(name)`, `robot.requireActuator<T>(name)` | A device of a robot named in C++ (throws when missing); `findSensor` / `findActuator` for a name read in a file (null) |
| `connect()` | Builds the default shared physics once if no backend was connected, then activates the robots (no device may be added after it); call once before stepping a directly constructed cell |
| `step(dt)`, `reset(seed)` | Advances the physical world, or starts a new episode; use the owning mission or simulation when present |
| `getResources()` | The `ResourceManager` shared by all robots of the cell |
| `physicsOptions()` | Physics options applied after `ScenarioLogic::setup`. Set them there: floating base, gravity compensation, time step, `armature`, `damping`, and `exact_inertia`. The world still supplies its bodies and floor |
| `worldFrame()` | The entity for the world frame, with the z-axis pointing up. Attach objects fixed in the world here; a floating robot’s root moves |
| `getDevices()` | The `RobotRuntime` of the devices fixed to the cell (world file `cell:`): a robot without joints, with the id `cell`, not in `robots()`. Its resources are `cell.<device>`: `getDevices().robot().requireSensor<Camera>("top_camera")` |
| `getDesc()` | `CellDesc const&` (entities, physics fidelity, assets) |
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

## 🧳 `StandaloneCell`, `StandaloneMission`, `StandaloneSimulation` (and `StandaloneRobot`)

Each layer has a standalone class with similar ownership rules. `open` returns a [`Result`](result.md), and `step(dt)` delegates to the owned object. Each instance owns a private ECS world, which is destroyed last. Instances can be move-constructed, but cannot be copied or assigned.

Use these classes in programs without a window, such as tests, the headless host, demo applications, or RL environments. The simulator shares its world with the renderer and manages that world separately.

| Class | Layer | Owns | Scenario logic |
|-------|-------|------|----------------|
| [`StandaloneRobot`](robot.md#-get-a-robot-in-one-call) | Robot | the world and one `RobotRuntime` | none |
| `StandaloneCell` | Cell | the world and a `RoboticCell` (physics built, first episode started) | none: no job, the program moves the robots |
| `StandaloneMission` | Mission | the world and a `Mission` (with its `RoboticCell`) | supplied in C++; owned by the caller |
| `StandaloneSimulation` | Package | the world, a `Simulation`, and the plugin library when there is one | supplied in C++ and owned by the caller (`open`), or created and owned by the plugin (`openPlugin`) |

```mermaid
classDiagram
    direction LR
    class StandaloneCell {
        +open(desc, seed)$ Result
        +cell() RoboticCell&
        +step(dt)
    }
    class StandaloneMission {
        +open(desc, spec, logic)$ Result
        +mission() Mission&
        +cell() RoboticCell&
        +step(dt)
    }
    class StandaloneSimulation {
        +open(scenario or file, logic)$ Result
        +openPlugin(file, setup)$ Result
        +simulation() Simulation&
        +plugin() PluginSession*
        +step(dt)
    }
    StandaloneCell *-- World : destroyed last
    StandaloneCell *-- RoboticCell
    StandaloneMission *-- World : destroyed last
    StandaloneMission *-- Mission
    Mission *-- RoboticCell
    StandaloneSimulation *-- World : destroyed last
    StandaloneSimulation *-- PluginSession : openPlugin only
    StandaloneSimulation *-- Simulation : destroyed first
    Simulation *-- Mission
    PluginSession ..> ScenarioLogic : creates, frees
    Simulation ..> ScenarioLogic : calls
```

## 🏗 Creation and reset

`StandaloneMission::open` and `Simulation` both build a `Mission`. The mission builds its cell first, lets the scenario logic set it up, and only then connects the backend and starts the first episode. The creation of each robot in the cell is in [How a robot is created](robot.md#-how-a-robot-is-created).

```mermaid
sequenceDiagram
    participant App as Your program
    participant SM as StandaloneMission
    participant M as Mission
    participant Cell as RoboticCell
    participant Logic as ScenarioLogic
    App->>SM: open(desc, spec, &logic)
    SM->>SM: validate(desc, spec)
    SM->>M: Mission(world, desc, spec, nullptr, logic)
    M->>Cell: RoboticCell(world, desc, view)
    Note over Cell: one RobotRuntime per robot, devices, records
    M->>M: scheduler, faults, localization, one RobotContext per robot
    M->>M: connect the cameras to the perception
    M->>Logic: setup(mission, view)
    Note over Logic: adds skills, detectors; may set physicsOptions() or a backend
    M->>Cell: connect()
    Note over Cell: MuJoCo backend if none, hold(home)
    M->>M: skills of the spec, tree nodes
    opt spec.controller.planner
        M->>M: achieve(planner)
    end
    opt actors or story events
        M->>M: create the Story
    end
    M->>M: reset()
    M-->>SM: mission
    SM-->>App: Result#lt;StandaloneMission#gt;
```

`Mission::reset(seed)` starts an episode, at the end of the constructor and each time a program calls it:

```mermaid
sequenceDiagram
    participant M as Mission
    participant Sched as SkillScheduler
    participant Cell as RoboticCell
    participant WM as Beliefs
    participant Story
    participant Exec as PlanExecutor
    participant Logic as ScenarioLogic
    M->>Cell: getResources().restoreAll()
    M->>Sched: reset()
    M->>M: faults and perception random from the seed
    M->>Cell: reset(seed)
    Note over Cell: release grasps, seed the sensors, randomize the true poses
    M->>WM: clear(), add each prop at its described pose
    opt a story
        M->>Story: reset(world of the mission, seed)
    end
    M->>M: loadTree()
    opt a planner
        M->>Exec: reset(seed)
    end
    M->>Logic: reset(mission, seed)
```

`StandaloneSimulation::openPlugin` loads the plugin before it builds the `Simulation`, which builds the mission as above:

```mermaid
sequenceDiagram
    participant App as Your program
    participant SS as StandaloneSimulation
    participant PS as PluginSession
    participant Sim as Simulation
    participant M as Mission
    App->>SS: openPlugin(file, setup)
    SS->>PS: setHeadless(true), scan(setup.plugins)
    SS->>PS: prepare(file)
    Note over PS: finds plugin.yaml, loads the library, creates the ScenarioLogic
    PS-->>SS: Ready, or an error
    SS->>SS: loadScenario(file, assets) or setup.scenario(assets)
    SS->>Sim: Simulation(world, scenario, nullptr, plugin.logic())
    Sim->>M: Mission(world, cell, mission, view, logic)
    Sim->>Sim: compile the assertions and stop_when
    Note over Sim: a typo is a load error
    SS->>PS: attach(simulation)
    SS->>PS: start()
    SS-->>App: Result#lt;StandaloneSimulation#gt;
```

`StandaloneCell::open(desc, seed)` is shorter: `validate(desc)`, `RoboticCell(world, desc)`, `connect()`, `reset(seed)`. It builds the default shared MuJoCo backend. To connect another backend before `connect()`, construct the cell directly or use `ScenarioLogic::setup`.

## 🧳 `StandaloneMission`

`StandaloneMission::open(desc, spec = {}, logic = nullptr)` builds a cell and its mission without a scenario file. The empty `MissionSpec` leaves the program in control of which skills to request.

The following excerpt uses the robot and cube from `LayerExamples.TaskRunsOneSkill` in `tests/Examples/TestLayerExamples.cpp`. Run it from the repository root so that the model path resolves.

```cpp
#include "RobotIK/Autonomy/Skills/MotionSkills.hpp"
#include "RobotIK/Mission/StandaloneMission.hpp"

// Inside a function that returns a robotik::Result.
robotik::EntityDesc arm;
arm.id = "arm";
arm.type = robotik::EntityDesc::Type::Robot;
arm.model = "data/packs/robotik.robots.generic.arm6/robot_6axis.urdf";
robotik::EntityDesc cube;
cube.id = "cube";
cube.shape = robotik::ShapeDesc{};
cube.pose.position = robotik::Vector3(0.4, 0.2, 0.02);
robotik::CellDesc description;
description.entities = { arm, cube };

ROBOTIK_TRY_LET(opened, robotik::StandaloneMission::open(std::move(description)));
robotik::Mission& mission = opened.mission();
auto const raise = mission.skills().add<robotik::MoveJointSkill>(
    { .name = "Raise" }, "joint2", robotik::Radians(0.5));
robotik::SkillState const state = mission.run(raise, robotik::Seconds(10.0));
```

To supply scenario logic, pass it as the third argument: `StandaloneMission::open(std::move(description), std::move(spec), &logic)`. Declare the logic before the opened mission, so that it outlives the mission. The mission calls `setup` and the first `reset` before `open` returns.

The callbacks have different access rights:

| Callback | Receives | Use |
|----------|----------|-----|
| `setup`, `reset` | `Mission&` | Register skills and detectors, configure the cell, initialize the episode |
| `act` | `RobotContext&` | Command from measurements and beliefs |
| `simulate` | `RoboticCell&` | Simulate what the world does by itself |
| `observe`, `measure` | `Mission const&` | Read the truth and publish metrics |

See [`ScenarioLogic`](scenario-logic.md) for the callback signatures. Plugin loading belongs to the Package layer: use `StandaloneSimulation::openPlugin` to load a plugin library.

## 🎬 `StandaloneSimulation`

`StandaloneSimulation` runs a scenario without a window and owns its simulation and world. With `openPlugin`, it also manages the plugin library and its scenario logic. Build the package with `make robotik_hello_world` before running this example.

```cpp
#include "RobotIK/Package/StandaloneSimulation.hpp"

// Find the plugin package from the scenario path and load its scenario logic.
// Inside a function that returns a robotik::Result, from the repository root.
ROBOTIK_TRY_LET(opened, robotik::StandaloneSimulation::openPlugin(
    "build/linux-gcc-debug/lib/robotik/plugins/HelloWorld/scenarios/reach.scenario.yaml"));
robotik::Simulation& simulation = opened.simulation();
while (!simulation.finished())
{
    opened.step(robotik::Seconds(0.01));
}
bool const passed = simulation.passed();
```

| Member | Behaviour |
|--------|-----------|
| `open(scenario, logic)`, `open(file, logic)` | Creates a simulation from a scenario object or file, with scenario logic supplied and owned by the caller |
| `openPlugin(file, setup)` | Finds the package containing the file, loads its library, creates its scenario logic, builds the simulation, and starts the plugin |
| `step(dt)` | Steps the simulation unless the plugin controls the clock, then calls the plugin’s update method |
| `simulation()`, `plugin()`, `getWorld()` | Returns the simulation, the `PluginSession` (null when created with `open`), or the world |

`StandaloneSimulation::PluginSetup` has two fields:

- `plugins` adds a folder to the package search path, for example in tests.
- `scenario` supplies a function to load the scenario with the package’s asset packs. Experiment cases use it to apply overrides. If no function is supplied, `openPlugin` reads the file directly.

Destruction follows the order required by the plugin. First, the simulation is destroyed. Then, the plugin frees its scenario logic and closes its library. The world is destroyed last. Each instance manages its own plugin session.
