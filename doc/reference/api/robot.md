# 🤖 The robot: `Robot`, `RobotRuntime`, `RobotScene`, `StandaloneRobot`

[⏫ API reference](README.md)

One robot is seen through three classes. They do not give three robots: they give three rights on the same robot. This page explains how they fit and lists the methods you use most. Every method, with its contract, is in the Doxygen pages (`make doc`, then `doc/doxygen/html/index.html`) and in the comments of the headers.

## 🧭 Three classes, one robot

A skill must behave the same in a test, in the simulator and on the real robot. If it could read the true position of the robot, write the measure of a joint or step the physics, it would work in simulation and fail on the hardware. So the code that decides (a skill, a plan, a tree) gets a `Robot`, and the code that runs the robot (the cell, a test, a driver) gets a `RobotRuntime`. The runtime draws nothing: in the simulator, a `RobotScene` puts the robot in the ECS world of Compages and follows it. A motor program has no scene. `StandaloneRobot` is a helper: a runtime, its scene and its world, built in one call.

```mermaid
classDiagram
    direction LR
    class StandaloneRobot {
        +robot() Robot&
        +runtime() RobotRuntime&
        +getScene() RobotScene&
        +getWorld() World&
    }
    class RobotRuntime {
        +robot() Robot&
        +connect(backend)
        +step(dt)
        +reset()
        +hold(posture)
        +addSensor~T~(name)
        +addActuator~T~(name)
        +getTrueBase() BaseState
        +getPhysics() PhysicsWorld*
        +getTime() Seconds
        +setScene(hooks)
    }
    class SceneHooks {
        <<interface>>
        +followRobot(runtime)
        +publishReadings(runtime)
        +raycast()
    }
    class RobotScene {
        +getRoot() Entity
        +getLink(name) Entity
        +getJointLink(joint) Entity
        +getWorld() World&
    }
    class Robot {
        +getJoints() JointSet&
        +getSensors() SensorSet const&
        +getActuators() ActuatorSet&
        +requireFramePose(frame) Pose
        +inverseKinematics(frame, pose)
        +getBase() BaseState
        +getModel() Model const&
    }
    class RobotBackend {
        <<interface>>
        +attach(RobotIo)
        +reset(RobotIo)
        +write(RobotIo, dt)
        +read(RobotIo)
        +time()
        +getHealth() Health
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
    class RoboticCell
    class RobotContext {
        +robot Robot&
        +beliefs Beliefs&
        +time Seconds
        +team read-only robots
    }
    StandaloneRobot *-- World : owns, destroyed last
    StandaloneRobot *-- RobotRuntime : owns
    StandaloneRobot *-- RobotScene : owns, destroyed first
    RoboticCell *-- "1..*" RobotRuntime : owns one per robot
    RoboticCell *-- "1..*" RobotScene : owns one per robot
    RobotScene ..|> SceneHooks
    RobotRuntime o-- SceneHooks : setScene(), null without a scene
    RobotRuntime *-- Robot : owns, lends robot()
    RobotRuntime o-- RobotBackend : connect()
    RobotRuntime ..> PhysicsWorld : getPhysics(), null on hardware
    MujocoBackend ..|> RobotBackend
    MujocoBackend ..|> PhysicsWorld
    Robot *-- JointSet
    Robot *-- SensorSet
    Robot *-- ActuatorSet
    Robot *-- Kinematics
    RobotContext --> Robot : what a skill gets
```

| | `Robot` | `RobotRuntime` | `RobotScene` | `StandaloneRobot` |
|--|---------|----------------|--------------|-------------------|
| Is | the robot as a skill sees it | what runs the robot | the robot drawn in the simulator | a robot alone, with its world |
| Owns | joints, sensors, actuators, kinematics, estimated base | the `Robot`, the clock, the backend, the true base | the entities of the links, the root and the sensor readings | the ECS world, the `RobotRuntime` and its `RobotScene` |
| Can | read the measures and the sensors, command the joints and actuators, compute FK and IK | step, reset, write the measures, add devices, change a sensor, read the truth | follow the runtime after each step, give the entity of a link, cast rays through the boxes of the world | everything the runtime can, through `runtime()` |
| Cannot | step, read the truth, change or add a device, reach an entity, command another robot | reach an entity | move the robot | — |
| Who has it | a skill (`RobotContext::robot`), a tree node, a plan step | `RoboticCell`, a sensor, a backend, a grasp model, a test | `RoboticCell::getScene(runtime)`, the simulator panels | a program with its own loop, a test, a benchmark |
| Built by | the runtime only (private constructor) | you, from a URDF | you, on a runtime and a world | `StandaloneRobot::open(model, setup)` |
| Header | `Robot/Robot.hpp` | `Robot/RobotRuntime.hpp` | `Sim/RobotScene.hpp` | `Sim/StandaloneRobot.hpp` |

The runtime does not derive from `Robot`: it owns it. So a skill cannot cast its `Robot&` to the runtime, and the `Robot` does not even store the world, the backend or the true base. Three checks keep it so: the storage, the compiler (`tests/Robot/TestSkillAccess.cpp`), and the layers (`make check-layers` compiles the skills without `RobotRuntime.hpp`). The long story: [What a skill sees, what runs the robot](../../architecture/06-what-a-skill-sees.md).

## 🤔 Which one do I use?

```mermaid
flowchart TD
    A{What do you write?} -->|a skill, a tree node| R[take the Robot& you are given]
    A -->|a scenario logic| L[act gets the Robot<br/>simulate gets the cell, observe the mission:<br/>cell.runtime is the runtime]
    A -->|one robot, a few lines, no cell| S[StandaloneRobot::open]
    A -->|a backend, a sensor, a driver,<br/>a motor program| T[RobotRuntime<br/>+ RobotScene to draw it]
    A -->|several robots, objects, a plan| C[RoboticCell: one RobotRuntime per robot]
```

A localization (odometry, landmarks) reads the `Robot` and writes its result with `RobotRuntime::estimateBase`: it lives on the runtime side, in the scenario logic or the plugin (no demo does it yet; see `ROADMAP.md`).

Two things a skill does not find on its `Robot`: the time, given at each tick in `RobotContext::time` and `dt` (the clock is `RobotRuntime::getTime`), and the truth (a skill reads the beliefs and `Robot::getBase`; the true base is `RobotRuntime::getTrueBase`).

## 🏗 How a robot is created

A `Robot` is never built alone: the `RobotRuntime` builds it in its constructor, and only the runtime can. Two paths create a runtime: `StandaloneRobot::open` for one robot alone, and `RoboticCell` for each robot of a world.

`StandaloneRobot::open(model, setup)`:

```mermaid
sequenceDiagram
    participant App as Your program
    participant SR as StandaloneRobot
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
    SR-->>App: Result#lt;StandaloneRobot#gt;
    Note over App,SR: a loader that throws becomes the error of the Result
```

In a cell, the `RoboticCell` constructor makes one runtime per robot of the `CellDesc`, then adds the devices of the world file. The backend comes later, in `connect()`, so that a scenario logic can change the physics options or plug its own backend in its `setup`:

```mermaid
sequenceDiagram
    participant Owner as Mission or StandaloneCell
    participant Cell as RoboticCell
    participant RT as RobotRuntime
    participant Robot
    participant BE as MujocoBackend
    Owner->>Cell: RoboticCell(world, desc, view)
    Cell->>Cell: validate(desc)
    loop each robot of the desc
        Cell->>RT: RobotRuntime(model, tool mount, shared resources)
        RT->>Robot: Robot(urdf, tool, resources)
        Cell->>RT: setId(id)
        Cell->>Cell: RobotScene(world, runtime, view)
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

What `Mission::step` does with the robot: the mission ticks the skills, then its cell (`RoboticCell::step`) moves the robots. The skills command during the tick; the runtime moves the robot after; the sensors read the result for the next tick.

```mermaid
sequenceDiagram
    participant Mission
    participant Sched as SkillScheduler
    participant Skill
    participant Cell as RoboticCell
    participant Robot
    participant RT as RobotRuntime
    participant BE as RobotBackend
    participant PW as PhysicsWorld
    participant Sensors
    Mission->>Sched: update(contexts)
    Sched->>Skill: tick(RobotContext)
    Skill->>Robot: getJoints().moveTo(joint, target)
    Cell->>RT: secure()
    Note over RT: failed actuators go to their safe state
    Cell->>RT: write(dt)
    RT->>BE: write(RobotIo, dt)
    Cell->>PW: advance(dt), once for every robot
    Cell->>RT: read(dt)
    RT->>BE: read(RobotIo)
    BE->>RT: measureJoint, measureBase (through RobotIo)
    RT->>BE: time(), getHealth()
    Note over RT: a lost link fails the actuator resources
    Cell->>RT: sense()
    RT->>Robot: kinematics on the measured joints
    RT->>RT: drawn entities at the true base
    RT->>Sensors: update(runtime, time)
    Note over Cell: then bodies, grasps, contacts
    Note over Mission: then truth beliefs, story, act / simulate / observe
```

With several robots, the cell calls `secure` and `write` for all of them, advances the shared physics once, then calls `read` and `sense` for all of them. A `StandaloneRobot` without a cell calls the parts in a row: `runtime().step(dt)`. This step also advances the physics of the backend, if the backend is one.

The runtime has a life in three stages. It is `CONFIGURED` when it is built: devices and the backend may be added. `prepare()` reserves the memory of the cycle and fixes the devices (`PREPARED`). `activate()` allows the steps (`ACTIVE`). `deactivate()` puts the actuators in their safe state, and `cleanup()` allows devices again. A step of a runtime that is not active activates it first, and `RoboticCell::connect` activates every robot of the cell. `prepare()` also lets each sensor find its link once. After `activate`, a step of a robot without sensors allocates no memory, even when it plays a planned move (`MotionPlayer`) and searches joint values with `solveIK` on a frame index: `make rt-witness` checks it.

`step(dt)` does not throw for a problem of the robot. It returns a `StepStatus`: `OK`, `UNHEALTHY` (the backend lost the robot) or `INVALID_PERIOD` (a `dt` that is not positive and finite; nothing moved).

## 🧳 Get a robot in one call

```cpp
// In a function that returns a robotik::Result (see Errors: result.md)
ROBOTIK_TRY_LET(arm, robotik::StandaloneRobot::open("robotik.robots.generic.arm6.robot_6axis"));  // a missing model goes up as a message
robotik::RobotRuntime& runtime = arm.runtime();              // what runs it (arm.step(dt) is runtime.step(dt))
robotik::Robot& robot = runtime.robot();                      // what a skill gets
robotik::JointSet& joints = robot.getJoints();
joints.moveTo(joints.requireRevolute("joint2"), 0.3_rad);
runtime.step(0.01_s);                                         // only the runtime makes time pass
```

`StandaloneRobot::open(model, setup)` returns a [`Result`](result.md) and takes a URDF file or an asset id ([Assets](assets.md)). Its `StandaloneRobot::Setup` has four fields, all with a default: `tool` (a `ToolMount { urdf, flange = "flange", mount = "tool_mount" }`; no URDF for a robot without tool), `home` (a [`JointPosture`](joints.md#-jointposture)), `physics` (`std::optional<MujocoOptions>`; `std::nullopt` for no physics), and `backend` (a function that builds another backend from the URDF and the tool: a driver of real motors, a kinematic model; when given, `physics` is not used):

```cpp
auto legs = robotik::StandaloneRobot::open(
    "legs.urdf",
    { .physics = robotik::MujocoOptions{ .floating_base = true, .floor = true } });
```

```cpp
// A driver of real motors instead of MuJoCo (a RobotBackend that sees a RobotIo).
auto real = robotik::StandaloneRobot::open(
    "robotik.robots.generic.arm6.robot_6axis",
    { .backend = [](std::filesystem::path const&, robotik::ToolMount const&)
      { return std::make_unique<MyDriver>("/dev/ttyUSB0"); } });
```

## 🤖 `Robot`: the methods you use most

| Method | Does |
|--------|------|
| `getJoints()` | The joints: measured state and commands ([Joints](joints.md)) |
| `getSensors()` | The sensors, read only (`first<Camera>()`, `find<Imu>("imu")`) |
| `getActuators()` | The actuators, to command ([Actuators](actuators.md)) |
| `requireFramePose("frame")`, `requireWorldPose("frame")` | Forward kinematics, in the base frame or the world frame |
| `inverseKinematics("frame", pose, goal)` | Joint values that put a frame at a pose, or nothing |
| `getKinematics().solveIK(frameId, pose, seed, solution, goal)` | Same search in the control cycle: the frame found once (`getFrameId`), the joint values written in your memory, no allocation |
| `getFramePose(link)` | Pose of a link found once (`requireLink`), in the base frame, without a search by name |
| `requireLink("frame")` then `getWorldPose(link)` | A link found once, then its pose with no search by name (hot loops) |
| `getBase()` | The estimated base |
| `getModel()` | `Robot::Model`: name, URDF, work frame, joint names in `JointId` order |

## ⚙ `RobotRuntime`: the methods you use most

| Method | Does |
|--------|------|
| `RobotRuntime(urdf, tool, resources)` | Loads the joints and the kinematics from the URDF; no world; `tool` is a `ToolMount` |
| `robot()` | The `Robot` to give to the skills |
| `connect(backend)`, `step(dt)`, `reset()` | Plug what moves the joints, make time pass (returns a `StepStatus`), start an episode |
| `prepare()`, `activate()`, `deactivate()`, `cleanup()`, `getStage()` | The life of the runtime: fix the devices and reserve the memory, start, stop, allow devices again |
| `hold(posture)`, `setStartPose(pose)` | The home position, the start pose of the base |
| `addSensor<T>(…)`, `addActuator<T>(…)` | The only way to add a device |
| `measureJoint`, `measureBase`, `measureHolding` | What a backend or a driver writes after each step |
| `getTrueBase()`, `getTrueWorldPose(link)` | The truth, for sensors and checks |
| `getPhysics()`, `getHealth()` | The simulated world (null on hardware), and whether the backend drives the robot |
| `setScene(hooks)`, `getScene()` | The drawn scene that follows the robot (`SceneHooks`), or null |

## 🎨 `RobotScene`: the robot drawn in the simulator

`RobotScene(world, runtime, view)` (`Sim/RobotScene.hpp`) loads the robot and its tool into the ECS world of Compages, then hooks itself on the runtime with `setScene`. After each step, the runtime calls `followRobot` (before the sensors sample) and `publishReadings` (after them). The scene moves the link entities to the measured joints, puts the root at the true base, and sets each new sensor reading on the entity of the sensor link. A range scanner also casts its rays through the boxes of the world with `raycast`. The scene must be destroyed before its runtime; it removes itself from the runtime. In a cell, `RoboticCell::getScene(runtime)` gives the scene of a robot; `StandaloneRobot::getScene()` gives the one of a robot alone.

The runtime knows only the interface `SceneHooks` (`Robot/SceneHooks.hpp`). So it builds and links without Compages World: `make rt-witness` checks it ([ROADMAP-TEMPS-REEL.md](../../../ROADMAP-TEMPS-REEL.md), phase P1).

## 🔌 `RobotBackend`, `RobotIo` and `PhysicsWorld`

One `ToolMount` (`Hal/ToolMount.hpp`) says how a tool is mounted: its URDF, the link of the robot that carries it (`flange`) and the link of the tool that lands on it (`tool_mount`). The kinematics, the `RobotScene` and MuJoCo (`MujocoBackend::loadRobot`) read the same one, and a cell fills it from the `attach:` block of the world file.

`RobotBackend` (`Hal/RobotBackend.hpp`) is the hardware abstraction layer of one robot: `attach`, `reset`, `step` (commands to the motors, encoders back as measures), `time`, `getHealth`. It sees the robot through a `RobotIo` (`Hal/RobotIo.hpp`): `countJoints`, `getJointName`, `findJoint`, `isPrismatic`, `getMode`, `getTarget`, `control(dt)`, `getEffort`, `getPosition`, `measureJoint`, `getTrueBase`, `measureBase`. A driver for real hardware implements `RobotBackend` alone, and `StandaloneRobot::open` builds it with `Setup::backend`. `PhysicsWorld` is what only a simulator knows: rays, wrenches, body poses, contacts, welds. `MujocoBackend` implements both. The contract for a driver (time, errors, safety) is at the top of `RobotBackend.hpp` and in [the concept page](../../architecture/07-backends.md).
