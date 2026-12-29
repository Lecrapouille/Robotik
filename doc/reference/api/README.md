# 📘 API reference

[⏫ Reference](../README.md)

Each page groups related classes used in plugins. It lists their headers, explains how the classes work together, and describes the most frequently used methods.

For the full API reference, including method contracts, run `make doc` from the repository root. Then open `doc/doxygen/html/index.html` in a browser. Doxygen generates this reference from the comments in the headers.

The code uses these conventions:

- The namespace is `robotik`.
- Headers belong to layers: `RobotIK/Robot/` (one robot), `RobotIK/Simulation/Cell/` (robots and objects in one physics), `RobotIK/Autonomy/` (skills, beliefs, planner), `RobotIK/Mission/` (a job in C++), and `RobotIK/Simulation/Package/` (files and plugins). Below the robot, `RobotIK/Hal/` and `RobotIK/Simulation/Backends/` connect the physics or the hardware. Shared types are in `RobotIK/Common/`; the 3D view is in `RobotIK/Viewer/`. The diagram below shows which library holds which headers. See [Architecture](../../architecture/README.md) and the [glossary](../glossary.md).
- File readers return a `Result`. Propagate errors with `ROBOTIK_TRY`, `ROBOTIK_TRY_ASSIGN` or `ROBOTIK_TRY_LET`. Programming errors throw exceptions. See [Errors](result.md).
- Parameter names start with `p_`; member names start with `m_`.
- Physical quantities use SI units: metres, radians, seconds, newtons. Their types, such as `Seconds` and `Radians`, come from `RobotIK/Common/Math.hpp` and match those in Compages (`compages::si`). The same header gives `distance(a, b)` and `planarDistance(a, b)` (X and Y only) between two points or two poses, as a `Length`. `RobotIK/Common/Mobility/WheelLayout.hpp` turns the velocity of a mobile base into one speed per wheel and back, for a differential, Mecanum or Kiwi base; `integrate` moves a pose along an exact arc ([Holonomic grid](../../case-studies/holonomic-grid.md)). `RobotIK/Common/Estimation/ConstantVelocity.hpp` smooths a measured position and estimates its speed along one axis (a [Kalman filter](../glossary.md)), and says if a measure fits its doubt (`mahalanobis`): the people tracker and the tracking of objects (`Beliefs::Tracking`) use it. `RobotIK/Common/Estimation/Existence.hpp` filters how sure the robot is that a thing is there, with a hysteresis (an [existence confidence](../glossary.md)).
- The z-axis points up, as in URDF.

![Four libraries, from the robot to the 3D view: librobotik-runtime (Common, Hal, Robot), librobotik-autonomy (Autonomy, Mission), librobotik-simulation (Sim, Cell, Package, Backends) and librobotik-viewer. For each one: its public headers, the third parties seen in them, and the third parties hidden in src/RobotIK.](../../architecture/images/public-and-private.svg)

Only the headers of `include/RobotIK/` are public: the classes of this page. The files of `src/RobotIK/` (the planner engine, the MuJoCo code, the Kairos glue) can change at any time, and a plugin never includes them. A plugin links `librobotik-simulation`; a program for a real robot links `librobotik-autonomy` or `librobotik-runtime` ([Which library does a program link?](../../architecture/02-the-layers.md#-which-library-does-a-program-link)).

| I want to… | Use | Page |
|------------|-----|------|
| Write a plugin entry point | `Plugin`, `Host`, `Canvas` | [Plugin API](plugin.md) |
| Add behaviour to a simulation | `ScenarioLogic` | [`ScenarioLogic`](scenario-logic.md) |
| Run a job: skills, controller, beliefs | `Mission` | [`Mission`](robotic-cell.md#-mission-what-the-robots-do) |
| Read the world state, simulation time, and ground truth | `RoboticCell` (and `Simulation` for the verdict) | [`RoboticCell`](robotic-cell.md#-roboticcell-what-exists) |
| Run a plugin scenario without a window | `StandaloneSimulation::openPlugin` | [`StandaloneSimulation`](robotic-cell.md#-standalonesimulation) |
| See a simulation in a window, or take a picture of it without a screen; several copies side by side | `Viewer`, `RenderedScene`, `OffscreenGpu`, `Mosaic` | [Show a simulation in a window](../../guides/show-a-simulation-in-a-window.md) |
| Choose between the robot API, its runtime, and a standalone robot | `Robot`, `RobotRuntime`, `StandaloneRobot` | [The robot](robot.md#-three-classes-one-robot) |
| Read joints and sensors or compute kinematics from a skill | `Robot` | [The robot](robot.md#-robot-the-methods-you-use-most) |
| Step a robot, connect a backend, read ground truth, or write a driver | `RobotRuntime`, `RobotBackend`, `PhysicsWorld` | [The robot](robot.md#-robotruntime-the-methods-you-use-most) |
| Create a robot without a cell | `StandaloneRobot::open` | [The robot](robot.md#-get-a-robot-in-one-call) |
| Create robots and objects in one physics, without a job | `StandaloneCell::open` | [`RoboticCell`](robotic-cell.md#-standalonecell-standalonemission-standalonesimulation-and-standalonerobot) |
| Command joints or set a posture | `JointSet`, `JointPosture` | [Joints](joints.md) |
| Jog the robot, save positions, replay a trajectory | `TeachPendant`, `TrajectoryPlayer` | [`TeachPendant` and `TrajectoryPlayer`](teach-pendant.md) |
| Control a gripper or motor | actuators | [Actuators](actuators.md) |
| Write, run, cancel, or inspect skills | `Skill`, `RobotContext`, `SkillScheduler` | [Skills](skills.md) |
| Reserve robot resources or inject faults | `ResourceManager`, `FaultInjector` | [Resources and faults](resources.md) |
| Process images or update beliefs | `CameraDetector`, `PerceptionPipeline`, `Beliefs` | [Perception and beliefs](perception.md) |
| Publish metrics for assertions | `Metrics` | [Metrics](metrics.md) |
| Find a 3D model | `AssetResolver` | [Assets](assets.md) |
| Create an RL environment | `Environment`, `SimulationEnvironment` | [Learning](learning.md) |
| Report or propagate an error, or throw an exception | `Result`, `ROBOTIK_TRY`, `ROBOTIK_TRY_ASSIGN`, `ROBOTIK_TRY_LET`, `require` | [Errors](result.md) |
| Load a scenario, experiment, or trajectory in C++ | `loadScenario`, `Experiment` | [Scenario objects](scenario-objects.md) |
| Play a scenario or an experiment to its end, as robotik-run does | `openScenario`, `playRun`, `playExperiment` | [Scenario objects](scenario-objects.md#-play-a-run-to-its-end) |

To include the full public API, use `#include "RobotIK/RobotIK.hpp"`.
