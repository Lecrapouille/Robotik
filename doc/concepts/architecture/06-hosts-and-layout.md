# 🔌 Hosts, plugins and the source layout

[⏫ Architecture](README.md)

## 🖼 Rendering is separate

Compages draws the 3D world. RobotIK does not render anything itself:

![RobotIK draws through a SceneView, implemented by Compages.](../images/rendering.svg)

The core runs without a window. This is required for CI, tests, RL, benchmarks, servers, and thousands of episodes. The graphical simulator is a **client** of RobotIK, not its centre.

## 🔌 Hosts and plugins

![The two hosts load a plugin through a PluginSession; the plugin binds its scenario logic to the Simulation.](../images/hosts-and-plugins.svg)

The border between host and plugin is a **C ABI** (`include/RobotIK/Package/Plugin/PluginABI.h`): no C++ class, container or exception crosses it. `PluginAPI.hpp` wraps it in C++ for plugin authors. The manifest `plugin.yaml` is read without loading the library; the library is loaded only for the chosen scenario. Details in [Your first plugin](../../tutorials/04-your-first-plugin.md).

## 📁 Source layout

```text
include/RobotIK/          public headers (one umbrella: RobotIK.hpp)
src/RobotIK/              implementation and private headers, same folders (one library, robotik-core)
src/sim/                  robotik-sim (ImGui window, panels; --headless runs as robotik-run)
src/run/                  robotik-run (a main of one line: the headless run of src/host/)
src/host/                 robotik-host, shared by the hosts: the headless run (CLI, reports) and the TCP socket of another simulator (--external)
demos/<Name>/             one plugin each; demos/plugin.mk is the shared build recipe
data/packs/<id>/          shared asset packs (robots, tools)
tests/                    unit tests (GoogleTest)
external/                 third-party sources (downloaded)
```

| `include/RobotIK/` | Contents |
|--------------------|----------|
| `Common/` | `Math.hpp` (units, `Pose`, `Quaternion`, `Vector3`, from Compages), `Result.hpp`, `Signal.hpp`, `Config.hpp` (editable YAML tree), `Random.hpp` (`Seed`), `Version.hpp`, `Condition.hpp` (compiled conditions), `Metrics.hpp` |
| `Hal/` | What a backend implements and sees: `RobotBackend` (the hardware abstraction layer of one robot), `RobotIo` (joint commands in, measures out), `PhysicsWorld` (rays, contacts, body poses: simulation only), `JointTypes`, `Measurements`, `ToolMount`, `Clock`, `Pacer` |
| `Backends/Mujoco/` | `MujocoBackend`: a `RobotBackend` and the `PhysicsWorld` of its world; it sees `Hal/` only, never a robot class |
| `Backends/External/` | `ExternalWorld`: the world of another simulator that owns the physics and the time; each robot measures what it sends ([Another simulator](../../reference/external-simulator.md)) |
| `Robot/` | `Robot` (and `Robot::Model`), `RobotRuntime`, `StandaloneRobot` (`StandaloneRobot::open`), `JointSet`, `LinkRef`, `Kinematics` (Pinocchio), `SceneView` (rendering hooks), `Devices`, `Resources`, actuators (`Motor`, `JointGroup`, `VacuumGripper`), `TeachPendant`, `Trajectory` (waypoints, `toCartesian`, `toJoint`), `TrajectoryPlayer` |
| `Robot/Sensors/` | `Sensor`, `Camera`, `Imu`, `RangeScanner`, `ForceTorqueSensor`, noise models, `Image` |
| `Robot/Assets/` | `AssetPack` (a `pack.yaml`), `AssetResolver` (`robotik.tools.vacuum` → file) |
| `Robot/Components/` | Compages components for robots and objects |
| `Cell/` | `CellDesc` (entities, physics fidelity, assets: what exists), `RoboticCell` (robots, objects, physics, truth, world queries, clock) |
| `Mission/` | `MissionSpec` (controller, faults, perception, story, parameters: what to do), `Mission` (controller, scheduler, beliefs; owns its `RoboticCell`), `StandaloneMission`, `ScenarioLogic`, `FaultInjector` |
| `Autonomy/` | `SkillScheduler`, `RobotContext`, `Status`, `TreeTypes` |
| `Autonomy/Skills/` | `Skill`, `MotionSkills` (`Home`, `MoveJoint(s)`, `MoveTCP`, `Stop`), `SkillNodes` (BT bridge) |
| `Autonomy/Perception/` | `CameraDetector`, `PerceptionPipeline`, `Detection`, `Beliefs`, `Localization` |
| `Autonomy/Planning/` | `Pddl` (symbols, domain schema), `PlannerSpec`, `PlanningDomain` (observers, bindings), `PlanningEngine` (Kairos behind it), `PlanExecutor` (plan → behavior tree, checks, replans), `PlanGraph` |
| `Cell/Grasp/` | `GraspModel`: how a gripper holds an object, per physics fidelity (`AbstractGrasp`, `RigidGrasp`); container geometry |
| `Mission/Learning/` | RL: `Environment`, `Space`, `SimulationEnvironment`, `EnvironmentPool`, `EpisodeLog` |
| `Autonomy/Agents/` | `Agent`, `Observation`, `Action`: a brain that maps observations to actions |
| `Package/` | `Simulation` (scenario = cell + verdict), `StandaloneSimulation` (a simulation and its world, headless), `RunReport` |
| `Package/Scenario/` | `World`, `Scenario`, `Experiment`, `Assertions`, `Trajectory`, `PackagePath`, `FileRole` |
| `Package/Plugin/` | `PluginABI.h` (C border), `PluginAPI.hpp` (C++ helper), `PluginCatalog`, `PluginSession`, `PluginManager`, `PluginHost` |
