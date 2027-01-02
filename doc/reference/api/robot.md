# 🤖 The robot: `Robot`, `RobotRuntime`, `RobotScene`

[⏫ API reference](README.md)

One robot is seen through three classes. They do not give three robots: they give three rights on the same robot. This page explains how they fit and lists the methods you use most. Every method, with its contract, is in the Doxygen pages (`make doc`, then `doc/doxygen/html/index.html`) and in the comments of the headers.

## 🧭 Three classes, one robot

A skill must behave the same in a test, in the simulator and on the real robot. If it could read the true position of the robot, write the measure of a joint or step the physics, it would work in simulation and fail on the hardware. So the code that decides (a skill, a plan, a tree) gets a `Robot`, and the code that runs the robot (the cell, a test, a driver) gets a `RobotRuntime`. The runtime draws nothing: in the simulator, a `RobotScene` puts the robot in the ECS world of Compages and follows it. A motor program has no scene. `RobotScene::open` builds a scene with its own runtime and world.

```mermaid
classDiagram
    direction LR
    class RobotRuntime {
        +robot() Robot&
        +connect(backend)
        +step(dt)
        +reset()
        +hold(posture)
        +addSensor~T~(name)
        +addActuator~T~(name)
        +trueBase() BaseState
        +physics() PhysicsWorld*
        +time() Seconds
    }
    class RobotScene {
        +open(model)$
        +robot() Robot&
        +runtime() RobotRuntime&
        +step(dt)
        +followRobot()
        +publishReadings()
        +raycast()
        +root() Entity
        +link(name) Entity
        +jointLink(joint) Entity
        +world() World&
    }
    class Robot {
        +joints() JointSet&
        +sensors() SensorSet const&
        +actuators() ActuatorSet&
        +requireFramePose(frame) Pose
        +inverseKinematics(frame, pose)
        +base() BaseState
        +model() Model const&
    }
    class RobotBackend {
        <<interface>>
        +attach(RobotIo)
        +reset(RobotIo)
        +write(RobotIo, dt)
        +standBy(RobotIo, dt)
        +read(RobotIo)
        +time()
        +health() Health
    }
    class PhysicsWorld {
        <<interface>>
        +advance(dt)
        +raycast()
        +wrench()
        +bodyPose()
        +contactList()
        +weld()
        +placeBody()
    }
    class MujocoBackend
    class SimulatedCell
    class RobotContext {
        +robot Robot&
        +beliefs Beliefs&
        +time Seconds
        +team read-only robots
    }
    RobotScene *-- World : open only
    RobotScene *-- RobotRuntime : open only
    SimulatedCell *-- "1..*" RobotRuntime : owns one per robot
    SimulatedCell *-- "1..*" RobotScene : owns one per robot
    RobotScene --> RobotRuntime : reads
    RobotRuntime *-- Robot : owns, lends robot()
    RobotRuntime o-- RobotBackend : connect()
    RobotRuntime ..> PhysicsWorld : physics(), null on hardware
    MujocoBackend ..|> RobotBackend
    MujocoBackend ..|> PhysicsWorld
    Robot *-- JointSet
    Robot *-- SensorSet
    Robot *-- ActuatorSet
    Robot *-- Kinematics
    RobotContext --> Robot : what a skill gets
```

| | `Robot` | `RobotRuntime` | `RobotScene` (borrowed world) | `RobotScene::open` (owned world) |
|--|---------|----------------|--------------|-------------------|
| Is | the robot as a skill sees it | what runs the robot | the robot drawn in the simulator | a robot alone, with its world |
| Owns | joints, sensors, actuators, kinematics, estimated base | the `Robot`, the clock, the backend, the true base | the entities of the links, the root and the sensor readings | the ECS world, the `RobotRuntime` and its `RobotScene` |
| Can | read the measures and the sensors, command the joints and actuators, compute FK and IK | step, reset, write the measures, add devices, change a sensor, read the truth | follow the runtime after each step, give the entity of a link, cast rays through the boxes of the world | everything the runtime can, through `runtime()` |
| Cannot | step, read the truth, change or add a device, reach an entity, command another robot | reach an entity | move the robot | — |
| Who has it | a skill (`RobotContext::robot`), a tree node, a plan step | `SimulatedCell`, a sensor, a backend, a grasp model, a test | `SimulatedCell::scene(runtime)`, the simulator panels | a program with its own loop, a test, a benchmark |
| Built by | the runtime only (private constructor) | you, from a URDF | you, on a runtime and a world | `RobotScene::open(model, setup)` |
| Header | `Robot/Robot.hpp` | `Robot/RobotRuntime.hpp` | `Simulation/Scene/RobotScene.hpp` | `Simulation/Scene/RobotScene.hpp` |

The runtime does not derive from `Robot`: it owns it. So a skill cannot cast its `Robot&` to the runtime, and the `Robot` does not even store the world, the backend or the true base. Three checks keep it so: the storage, the compiler (`tests/Robot/TestSkillAccess.cpp`), and the layers (`make check-layers` compiles the skills without `RobotRuntime.hpp`). The long story: [What a skill sees, what runs the robot](../../architecture/06-what-a-skill-sees.md).

## 🤔 Which one do I use?

```mermaid
flowchart TD
    A{What do you write?} -->|a skill, a tree node| R[take the Robot& you are given]
    A -->|a scenario logic| L[act gets the Robot<br/>simulate gets the cell, observe the mission:<br/>cell.runtime is the runtime]
    A -->|one robot, a few lines, no cell| S[RobotScene::open]
    A -->|a backend, a sensor, a driver,<br/>a motor program| T[RobotRuntime<br/>+ RobotScene to draw it]
    A -->|several robots, objects, a plan| C[SimulatedCell: one RobotRuntime per robot]
```

A localization (odometry, landmarks) reads the `Robot` and writes its result with `RobotRuntime::estimateBase`: it lives on the runtime side, in the scenario logic or the plugin. `WheelOdometry` (`Robot/Mobility/WheelOdometry.hpp`) adds the moves that the wheels measure (`MobileBase::velocity`) and gives the `BaseState` to write; a landmark corrects it. The skills read the estimate only with `localization: plugin`; with `truth`, `estimateBase` is ignored. The [line follower](../../case-studies/line-follower.md) corrects it with tags, the [holonomic grid](../../case-studies/holonomic-grid.md) with the lines of the floor.

An arm on a mobile base reaches farther when both move together. `MobileManipulator` (`Robot/Mobility/MobileManipulator.hpp`) takes the estimated base pose and the arm joints at each period and gives the base velocity (for `MobileBase::drive`) and the joint speeds that bring the tool to a target ([whole-body control](../glossary.md)). It allocates nothing in `track`. The [holonomic grid](../../case-studies/holonomic-grid.md#-reach-beyond-the-arm) uses it in `grid_reach`.

Two things a skill does not find on its `Robot`: the time, given at each tick in `RobotContext::time` and `dt` (the clock is `RobotRuntime::time`), and the truth (a skill reads the beliefs and `Robot::base`; the true base is `RobotRuntime::trueBase`).

## 🏗 How a robot is created

A `Robot` is never built alone: the `RobotRuntime` builds it in its constructor, and only the runtime can. Two paths create a runtime: `RobotScene::open` for one robot alone, and `SimulatedCell` for each robot of a world.

`RobotScene::open(model, setup)`:

```mermaid
sequenceDiagram
    participant App as Your program
    participant SR as RobotScene
    participant Res as AssetResolver
    participant RT as RobotRuntime
    participant Robot
    participant BE as RobotBackend
    App->>SR: open(model, setup)
    SR->>SR: create the ECS world
    alt model is not a file
        SR->>Res: resolve(asset id)
        Res-->>SR: URDF path, or an error
    end
    SR->>RT: RobotRuntime(urdf, setup.tool)
    RT->>Robot: Robot(urdf, tool, resources)
    RT->>RT: read the joints and their limits from the URDF
    SR->>SR: RobotScene(world, runtime): root entity, links, setScene
    Note over Robot: joints (JointSet), kinematics (Pinocchio), empty sensors and actuators
    alt setup.backend given
        SR->>BE: setup.backend(urdf, tool)
        SR->>RT: connect(backend)
    else setup.physics given
        SR->>BE: MujocoBackend(options), loadRobot(urdf, tool)
        SR->>RT: connect(backend)
    end
    RT->>BE: attach(RobotIo)
    SR->>RT: hold(setup.home)
    SR-->>App: Result holding a unique pointer to RobotScene
    Note over App,SR: a loader that throws becomes the error of the Result
```

In a cell, the `SimulatedCell` constructor makes one runtime per robot of the `CellDesc`, then adds the devices of the world file. The backend comes later, in `connect()`, so that a scenario logic can change the physics options or plug its own backend in its `setup`:

```mermaid
sequenceDiagram
    participant Owner as Mission or SimulatedCell
    participant Cell as SimulatedCell
    participant RT as RobotRuntime
    participant Robot
    participant BE as MujocoBackend
    Owner->>Cell: SimulatedCell(world, desc, view)
    Cell->>Cell: validate(desc)
    loop each robot of the desc
        Cell->>RT: RobotRuntime(model, tool mount, shared resources)
        RT->>Robot: Robot(urdf, tool, resources)
        Cell->>RT: setId(id)
        Cell->>Cell: RobotScene(world, runtime)
    end
    loop each robot (build)
        Cell->>RT: setStartPose(pose), hold(home)
        Cell->>RT: addActuator#lt;T#gt;(…), addSensor#lt;T#gt;(…)
    end
    Cell->>Cell: records of the props, bodies and tools
    Note over Owner: Mission only: ScenarioLogic::setup may set physicsOptions() or connect a backend
    Owner->>Cell: connect()
    alt no robot has a backend yet
        Cell->>BE: MujocoBackend(options), loadRobot(model, tool, prefix) per robot, bodies
        Cell->>RT: connect(shared backend)
    end
    Cell->>RT: hold(home)
    Owner->>Cell: reset(seed)
```

## ⏱ One step of a robot in a cell

What `Mission::update` does with the robot: the mission ticks the skills, then its cell (`SimulatedCell::step`) moves the robots. The skills command during the tick; the runtime moves the robot after; the sensors read the result for the next tick.

```mermaid
sequenceDiagram
    participant Mission
    participant Sched as SkillScheduler
    participant Skill
    participant Cell as SimulatedCell
    participant Robot
    participant RT as RobotRuntime
    participant BE as RobotBackend
    participant PW as PhysicsWorld
    participant Sensors
    Mission->>Sched: update(contexts)
    Sched->>Skill: tick(RobotContext)
    Skill->>Robot: shoulder.moveTo(target)
    Cell->>RT: secure()
    Note over RT: failed actuators go to their safe state
    Cell->>RT: write(dt)
    RT->>BE: write(RobotIo, dt)
    Cell->>PW: advance(dt), once for every robot
    Cell->>RT: read(dt)
    RT->>BE: read(RobotIo)
    BE->>RT: measureJoint, measureBase (through RobotIo)
    RT->>BE: time(), health()
    Note over RT: a lost link fails the actuator resources
    RT->>Robot: kinematics on the measured joints
    Note over Cell: copy the bodies and all robot poses, update the world
    Cell->>RT: sense()
    RT->>Sensors: update(runtime, time)
    Note over Cell: publish readings, update grasps and contacts
    Note over Mission: then truth beliefs, story, act / simulate / observe
```

The parts of a step are private: a program calls `step`, so no command goes out without the checks. With several robots, the cell calls `secure` and `write` for all of them, advances the shared physics once, then calls `read` and `sense` for all of them. Use `RobotScene::step(dt)` to run a single robot with its scene. This step also advances the physics of the backend, if the backend is one.

The runtime has a life in three stages. It is `CONFIGURED` when it is built: devices and the backend may be added. `prepare()` reserves the memory of the cycle and fixes the devices (`PREPARED`). `activate()` starts the drives and allows the steps (`ACTIVE`); it returns a [`Result`](result.md) that says why a robot did not start (a sensor on a link that is not there, a drive that refuses). `deactivate()` puts the actuators in their safe state, and `cleanup()` allows devices again. A step never activates: before `activate()`, or after `deactivate()`, it moves nothing and returns `StepStatus::NOT_ACTIVE`, so a stopped robot stays stopped. What an `open` returns is active (`RobotScene::open`, `SimulatedCell::open`, `Simulation::open`): the caller only steps it. What you build with a constructor, you activate: `RoboticCell::activate()` starts every robot of the cell or none. `prepare()` also lets each sensor find its link once. After `activate`, a step of a robot without sensors allocates no memory, even when it plays a planned move (`MotionPlayer`) and searches joint values with `solveIK` on a frame index: `make rt-witness` checks it.

`RobotRuntime::step(dt)` does not throw for a problem of the robot. It returns a `StepStatus`: `OK`, `UNHEALTHY` (the backend lost the robot) `INVALID_PERIOD` (a `dt` that is not positive and finite), `NOT_ACTIVE`, or `IN_CELL`: a robot of a `RoboticCell` does not step alone, because it would move the physics and the clock of the others. Nothing moves in the last three cases. `RoboticCell::step` gives the same answers, for real robots and for a `SimulatedCell`.

## 🧳 Get a robot in one call

| What the program needs | Entry point | Example |
|---|---|---|
| A robot with generated names | `simulate<robots::arm6::View>()` returns the scene and a view | [MoveJoint](../../../examples/01-MoveJoint.cpp) |
| A model chosen at startup | `RobotScene::open(model)` returns the scene. Bind an [axis](joints.md#-get-an-axis) once. | [CommandJoints](../../../examples/02-CommandJoints.cpp) |
| A skill with a deadline | `Simulation::openRobot(...)` provides a cell and a mission | [RunSkill](../../../examples/11-RunSkill.cpp) |
| A generated cell with several robots | `simulate<cells::two_arms::View>()` returns the simulation and a view of its robots | [TwoRobots](../../../examples/13-TwoRobots.cpp) |

Each call returns a [`Result`](result.md). The scene or simulation owns the robot. Keep the owner alive as long as you use the view.

For a URDF file or an [asset id](assets.md), `RobotScene::open(model, setup)` accepts these optional settings.

| `RobotScene::Setup` field | Effect |
|---|---|
| `tool` | Mount a tool on the flange. By default the robot has no extra tool. |
| `home` | Set the initial [posture](joints.md#-jointposture). |
| `physics` | Set the MuJoCo options. Use `std::nullopt` to omit the physics backend. |
| `backend` | Build a custom backend from the model path and tool. This overrides `physics`. |
| `devices` | Add sensors and actuators before the backend connects. The robot is active when `open` returns. |

```cpp
auto legs = robotik::RobotScene::open(
    "legs.urdf",
    { .physics = robotik::MujocoOptions{ .floating_base = true, .floor = true } });
```

```cpp
// A sensor on the wrist. The physics reads the devices when it is connected.
auto arm = robotik::RobotScene::open(
    "robotik.robots.generic.arm6.robot_6axis",
    { .devices = [](robotik::RobotRuntime& p_robot)
      { p_robot.addSensor<robotik::Imu>("imu", robotik::ImuDesc{ .parent = "link6" }); } });
```

```cpp
// A driver of real motors instead of MuJoCo (a RobotBackend that sees a RobotIo).
auto real = robotik::RobotScene::open(
    "robotik.robots.generic.arm6.robot_6axis",
    { .backend = [](std::filesystem::path const&, robotik::ToolMount const&)
      { return std::make_unique<MyDriver>("/dev/ttyUSB0"); } });
```

## 🤖 `Robot`: the methods you use most

| Method | Does |
|--------|------|
| `joints()` | The joints: measured state and commands ([Joints](joints.md)) |
| `sensors()` | The sensors, read only (`first<Camera>()`, `find<Imu>("imu")`) |
| `actuators()` | The actuators, to command ([Actuators](actuators.md)) |
| `requireFramePose("frame")`, `requireWorldPose("frame")` | Forward kinematics, in the base frame or the world frame |
| `inverseKinematics("frame", pose, goal)` | Joint values that put a frame at a pose, or nothing |
| `kinematics().solveIK(frameId, pose, seed, solution, goal)` | Same search in the control cycle: the frame found once (`frameId`), the joint values written in your memory, no allocation |
| `kinematics().frameJacobian(frameId, q, jacobian)` | Pose of a frame and how it moves with each joint (6 rows: linear then angular speed, base axes), in your memory, no allocation: for a speed controller |
| `framePose(link)` | Pose of a link found once (`requireLink`), in the base frame, without a search by name |
| `requireLink("frame")` then `worldPose(link)` | A link found once, then its pose with no search by name (hot loops) |
| `base()` | The estimated base |
| `model()` | `Robot::Model`: name, URDF, work frame, joint names in `JointId` order |

## ⚙ `RobotRuntime`: the methods you use most

| Method | Does |
|--------|------|
| `RobotRuntime(urdf, tool, resources)` | Loads the joints and the kinematics from the URDF; no world; `tool` is a `ToolMount` |
| `robot()` | The `Robot` to give to the skills |
| `connect(backend)`, `step(dt)`, `reset()` | Plug what moves the joints, make time pass (returns a `StepStatus`), start an episode |
| `prepare()`, `activate()`, `deactivate()`, `cleanup()`, `stage()` | The life of the runtime: fix the devices and reserve the memory, start, stop, allow devices again |
| `setHardware(profile)`, `hardware()` | The motors, and what a real machine must have to start ([Compile a robot](../../guides/compile-a-robot.md#-describe-the-motors)). `configure` calls it |
| `setCalibration(calibration)` | The errors of the encoders of this machine ([Calibrate a robot](../../guides/calibrate-a-robot.md)). Before `activate` |
| `acknowledge()` | A person agrees that the robot moves again after a lost link or an emergency stop. Until then it holds its position. Refused when another machine answers, or when a joint has no valid position or is outside its limits |
| `hold(posture)`, `setStartPose(pose)` | The home position, the start pose of the base |
| `addSensor<T>(…)`, `addActuator<T>(…)` | The only way to add a device |
| `measureBase` | Where the base is, for a program that moves it. The measures of the joints are written by the backend or the driver, through `RobotIo` |
| `trueBase()`, `trueWorldPose(link)` | The truth, for sensors and checks |
| `physics()`, `health()` | The simulated world (null on hardware), and whether the backend drives the robot |

## 🎨 `RobotScene`: the robot drawn in the simulator

`RobotScene(world, runtime)` (`Simulation/Scene/RobotScene.hpp`) loads the robot and its tool into the world of Compages. Destroy the scene before the runtime. The scene removes the obstacle queries it supplied to the range scanners.

For one robot, call `RobotScene::step(dt)`. A direct call to `RobotRuntime::step(dt)` leaves the drawn links and readings unchanged.

For several robots, call `SimulatedCell::step(dt)`. The cell copies all measured joints and bases with `followRobot()`, then updates the shared world once before the sensors sample. The scanners see the closest hit from physics or the boxes in the world. After sampling, `publishReadings()` puts each new reading on the entity of the sensor link.

## 🔌 `RobotBackend`, `RobotIo` and `PhysicsWorld`

One `ToolMount` (`Hal/ToolMount.hpp`) says how a tool is mounted: its URDF, the link of the robot that carries it (`flange`) and the link of the tool that lands on it (`tool_mount`). The kinematics, the `RobotScene` and MuJoCo (`MujocoBackend::loadRobot`) read the same one, and a cell fills it from the `attach:` block of the world file.

`RobotBackend` (`Hal/RobotBackend.hpp`) is the hardware abstraction layer of one robot: `attach`, `reset`, `step` (commands to the motors, encoders back as measures), `time`, `health`. It sees the robot through a `RobotIo` (`Hal/RobotIo.hpp`): `countJoints`, `jointName`, `findJoint`, `isPrismatic`, `mode`, `target`, `control(dt)`, `effort`, `position`, `measureJoint`, `trueBase`, `measureBase`. A driver for real hardware implements `RobotBackend` alone, and `RobotScene::open` builds it with `Setup::backend`. `PhysicsWorld` is what only a simulator knows: rays, wrenches, body poses, contacts, welds. `MujocoBackend` implements both. The contract for a driver (time, errors, safety) is at the top of `RobotBackend.hpp` and in [the concept page](../../architecture/07-backends.md).
