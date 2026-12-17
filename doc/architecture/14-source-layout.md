# 📁 Source layout

[⏫ Architecture](README.md)

This page is a map of the folders. Use it to find the file of a class. The layers are explained in [The layers](02-the-layers.md).

```text
include/RobotIK/          public headers (one umbrella: RobotIK.hpp)
src/RobotIK/              implementation and private headers, same folders (three libraries: robotik-rt, robotik-core, robotik-simulation; see The layers)
src/sim/                  robotik-sim (ImGui window, panels; --headless runs as robotik-run)
src/run/                  robotik-run (a main of one line: the headless run of src/host/)
src/host/                 robotik-host, shared by the hosts: the headless run (CLI, reports) and the TCP socket of another simulator (--external)
src/llm/                  robotik-llm-http, linked by the hosts: the language models over HTTP (OpenAI chat format, Anthropic Messages)
demos/<Name>/             one plugin each; demos/plugin.mk is the shared build recipe
data/packs/<id>/          shared asset packs (robots, tools)
tests/                    unit tests (GoogleTest)
external/                 third-party sources (downloaded)
```

| `include/RobotIK/` | Contents |
|--------------------|----------|
| `Common/` | `Math.hpp` (units, `Pose`, `Quaternion`, `Vector3`, from Compages), `Result.hpp`, `Signal.hpp`, `Random.hpp` (`Seed`), `Version.hpp`, `Condition.hpp` (compiled conditions), `Metrics.hpp` |
| `Hal/` | What a backend implements and sees: `RobotBackend` (the hardware abstraction layer of one robot), `RobotIo` (joint commands in, measures out), `PhysicsWorld` (rays, contacts, body poses: simulation only), `JointTypes`, `Measurements`, `ToolMount`, `Clock`, `Pacer` |
| `Simulation/Backends/Mujoco/` | `MujocoBackend`: a `RobotBackend` and the `PhysicsWorld` of its world; it sees `Hal/` only, never a robot class |
| `Simulation/Backends/External/` | `ExternalWorld`: the world of another simulator that owns the physics and the time; each robot measures what it sends ([Another simulator](../reference/external-simulator.md)) |
| `Robot/` | `Robot` (and `Robot::Model`), `RobotRuntime`, `RobotTeam` (the robots that run together: resources, devices, clock, order of a step), `JointSet`, `LinkRef`, `Kinematics` (Pinocchio), `Devices`, `Resources`, actuators (`Motor`, `JointGroup`, `VacuumGripper`), `TeachPendant`, `Trajectory` (waypoints, `toCartesian`, `toJoint`), `TrajectoryPlayer` |
| `Robot/Sensors/` | `Sensor`, `Camera`, `Imu`, `RangeScanner`, `ForceTorqueSensor`, noise models, `Image` |
| `Simulation/Scene/` | `RobotScene` (the robot drawn in the 3D world), `SceneView` (rendering hooks), `StandaloneRobot` (`StandaloneRobot::open`) |
| `Simulation/Assets/` | `AssetPack` (a `pack.yaml`), `AssetResolver` (`robotik.tools.vacuum` → file), `Config.hpp` (editable YAML tree) |
| `Simulation/Scene/Components/` | Compages components for robots and objects |
| `Simulation/Cell/` | `CellDesc` (entities, physics fidelity, assets: what exists), `RoboticCell` (a `RobotTeam` with objects, physics, scenes, truth, world queries) |
| `Mission/` | `MissionSpec` (controller, perception, dialog: what to do), `Mission` (on a `RobotTeam`: controller, scheduler, beliefs, cameras; no truth), `MissionDialog` (microphone, language model, speaker) |
| `Autonomy/` | `SkillScheduler`, `RobotContext`, `Status`, `TreeTypes` |
| `Autonomy/Skills/` | `Skill`, `MotionSkills` (`Home`, `MoveJoint(s)`, `MoveTCP`, `Stop`), `SkillNodes` (BT bridge) |
| `Autonomy/Perception/` | `CameraDetector`, `PerceptionPipeline`, `Detection`, `Beliefs`, `Localization` |
| `Autonomy/Planning/` | `Pddl` (symbols, domain schema), `PlannerSpec`, `PlanningDomain` (observers, bindings), `PlanningEngine` (Kairos behind it), `PlanExecutor` (plan → behavior tree, checks, replans), `PlanGraph` |
| `Simulation/Cell/Grasp/` | `GraspModel`: how a gripper holds an object, per physics fidelity (`AbstractGrasp`, `RigidGrasp`); container geometry |
| `Simulation/Story/` | Actors, events, queries and actions in a simulated mission |
| `Simulation/Faults/` | `FaultInjector` changes the availability of resources during a scenario |
| `Simulation/Learning/` | RL: `Environment`, `Space`, `SimulationEnvironment`, `EnvironmentPool`, `EpisodeLog` |
| `Autonomy/Agents/` | `Agent`, `Observation`, `Action`: a brain that maps observations to actions |
| `Simulation/Package/` | `SimulatedMission` (a `Mission` with its `RoboticCell`, story, faults and perception fidelity), `SimulatedMissionSpec`, `StandaloneMission`, `ScenarioLogic`, `Simulation` (scenario = simulated mission + verdict), `StandaloneSimulation` (a simulation and its world, headless), `RunReport` |
| `Simulation/Scenario/` | `World`, `Scenario`, `Experiment`, `Assertions`, `Trajectory`, `PackagePath`, `FileRole` |
| `Simulation/Package/Plugin/` | `PluginABI.h` (C border), `PluginAPI.hpp` (C++ helper), `PluginCatalog`, `PluginSession`, `PluginManager`, `PluginHost` |

## 🔄 Update the includes of a plugin

Keep the `RobotIK/` prefix. Use the same paths for the public headers under `include/` and the implementation under `src/`.

| Former path | Current path |
|-------------|--------------|
| `Backends/`, `Cell/` | `Simulation/Backends/`, `Simulation/Cell/` |
| `Sim/Assets/`, `Sim/Config.hpp` | `Simulation/Assets/`, `Simulation/Assets/Config.hpp` |
| Other files in `Sim/` | `Simulation/Scene/` |
| `Package/Faults.hpp` | `Simulation/Faults/Faults.hpp` |
| `Package/Story/`, `Package/Learning/`, `Package/Scenario/` | `Simulation/Story/`, `Simulation/Learning/`, `Simulation/Scenario/` |
| Other files in `Package/` | `Simulation/Package/` |

A plugin now includes `RobotIK/Simulation/Package/Plugin/PluginAPI.hpp`. Rebuild it with the same RobotIK build as the host.
