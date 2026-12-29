# 📁 Source layout

[⏫ Architecture](README.md)

This page is a map of the folders. Use it to find the file of a class. The layers are explained in [The layers](02-the-layers.md).

```text
include/RobotIK/          public headers (one umbrella: RobotIK.hpp)
src/RobotIK/              implementation and private headers, same folders (four libraries: robotik-runtime, robotik-autonomy, robotik-simulation, robotik-viewer; see The layers)
apps/sim/                  robotik-sim (ImGui window, panels; --headless runs as robotik-run)
apps/run/                  robotik-run (a main of one line: the headless run of apps/host/)
apps/host/                 robotik-host, shared by the hosts: the command line of the headless run and what it prints, and the TCP socket of another simulator (--external)
extensions/llm-http/                  robotik-llm-http, linked by the hosts: the language models over HTTP (OpenAI chat format, Anthropic Messages)
extensions/prolog/               robotik-prolog, linked by the hosts when SWI-Prolog is installed: the rules of a scenario (rules: x.pl)
demos/<Name>/             one plugin each; demos/plugin.mk is the shared build recipe
data/packs/<id>/          shared asset packs (robots, tools)
tests/                    unit tests (GoogleTest)
external/                 third-party sources (downloaded)
```

| `include/RobotIK/` | Contents |
|--------------------|----------|
| `Common/` | `Math.hpp` (units, `Pose`, `Quaternion`, `Vector3`, from Compages), `Result.hpp`, `Signal.hpp`, `Random.hpp` (`Seed`), `Version.hpp`, `Condition.hpp` (compiled conditions), `Metrics.hpp`, `Status.hpp` (`Status`: running, success, failure), `TreeTypes.hpp` (tree types without BlackThorn) |
| `Hal/` | What a backend implements and sees: `RobotBackend` (the hardware abstraction layer of one robot), `RobotIo` (joint commands in, measures out), `PhysicsWorld` (rays, contacts, body poses: simulation only), `JointTypes`, `Measurements`, `ToolMount`, `Clock`, `Pacer` |
| `Simulation/Backends/Mujoco/` | `MujocoBackend`: a `RobotBackend` and the `PhysicsWorld` of its world; it sees `Hal/` only, never a robot class; `MujocoRollers` hangs the rollers on the wheels of a mobile base |
| `Simulation/Backends/External/` | `ExternalWorld`: the world of another simulator that owns the physics and the time; each robot measures what it sends ([Another simulator](../reference/10-external-simulator.md)) |
| `Robot/` | `Robot` (and `Robot::Model`), `RobotRuntime` (stages, steps), `RobotTeam` (the robots that run together: resources, devices, clock, order of a step), `JointSet`, `LinkRef`, `Kinematics` (Pinocchio), `Devices`, `Resources`, actuators (`Motor`, `JointGroup`, `VacuumGripper`, `Speaker`), `TeachPendant`, `Trajectory` (waypoints, `toCartesian`, `toJoint`), `TrajectoryPlayer`, `Fidelity` |
| `Robot/Motion/` | planned moves: `MotionLimits`, `Motion`, `planJointMove`, `planLinearMove` (`MotionPlanning.hpp`), `MotionPlayer`, `MotionMeter`; only `src/runtime/Robot/Motion/Ruckig/` includes Ruckig |
| `Robot/Sensors/` | `Sensor`, `TypedSensor` (reading, latency, source: the part shared by the IMU, the range scanner and the force sensor), `Camera`, `Imu`, `RangeScanner`, `ForceTorqueSensor`, `Microphone`, noise models and `LatencyBuffer` (`Noise.hpp`), `Image` |
| `Simulation/Scene/` | `RobotScene` (the robot drawn in the 3D world), `SceneFeed` (what a view attaches to: the world, the steps, the cameras that wait for pictures), `StandaloneRobot` (`StandaloneRobot::open`) |
| `Simulation/Assets/` | `AssetPack` (a `pack.yaml`), `AssetResolver` (`robotik.tools.vacuum` → file) |
| `Simulation/Config/` | `ConfigNode` (editable YAML tree) |
| `Simulation/Scene/Components/` | Compages components for robots and objects |
| `Simulation/Cell/` | `CellDesc` (entities, physics fidelity, assets: what exists), `RoboticCell` (a `RobotTeam` with objects, physics, scenes, truth, world queries) |
| `Mission/` | `MissionSpec` (knowledge, role, planner, controller, perception, dialog: what to do), `Agenda` (the goals and their order), `Mission` (on a `RobotTeam`: controller, scheduler, beliefs, cameras; no truth), `MissionDialog` (microphone, language model, speaker); private, in `src/autonomy/Mission/`: `MethodRunner` (one method at a time: a tree, a plan or a GRAFCET), `Supervisor` (which goal, by which method), `Inquiry` (which question is worth asking), `RoleCheck` (what is checked before the run), `CameraFeed` (pictures to beliefs), `MissionQueries`, `StandardSkills` |
| `Autonomy/` | `Context.hpp` (`RobotContext`, `CellContext`), `Beliefs.hpp` (`Beliefs`) |
| `Autonomy/Skills/` | `Skill`, `CellSkill`, `SkillScheduler`, `MotionSkills` (`Home`, `MoveJoint(s)`, `MoveTCP`, `Stop`), `ObjectSkills` (`Detect`, `Above`, `Grasp`, `Release`), `SkillNodes` (the only header that includes BlackThorn) |
| `Autonomy/Perception/` | `CameraDetector` and `PerceptionPipeline` (`CameraDetector.hpp`), `Detection`, `Localization`, `PersonTracker` |
| `Autonomy/Dialog/` | `Conversation`, `LanguageModel`, `Tools` (dialog tools), `DomainTools`, `Describe` |
| `Autonomy/Grafcet/` | `GrafcetSpec`, `GrafcetController` |
| `Autonomy/Planning/` | public: `Pddl` (symbols, goals, domain schema), `PlannerSpec` (`KnowledgeSpec`: the files; `PlannerSpec`: the settings), `PlanningDomain` (observers, bindings, questions), `Observers` (ready to use), `Knowledge` (is a fact true now), `InferenceEngine` (a language of rules), `PlanExecutor` (plan → behavior tree, checks, replans), `PlanTypes`; private, in `src/autonomy/Planning/`: `PlanningEngine` (Kairos behind it), `PlanGraph`, `TreeText`, `ReactivePlan` and `Backchaining` (PA-BT), `Kairos/` |
| `Simulation/Cell/Grasp/` | `GraspModel`: how a gripper holds an object, per physics fidelity (`AbstractGrasp`, `RigidGrasp`); container geometry |
| `Simulation/Story/` | Actors, events, queries and actions in a simulated mission |
| `Simulation/Faults/` | `FaultInjector` changes the availability of resources during a scenario |
| `Simulation/Learning/` | RL: `Environment`, `Space`, `SimulationEnvironment`, `EnvironmentPool`, `EpisodeLog` |
| `Autonomy/Agents/` | `Agent`, `AgentObservation`: a brain that maps observations to actions |
| `Simulation/Package/` | `SimulatedMission` (a `Mission` with its `RoboticCell`, story, faults and perception fidelity), `SimulatedMissionSpec`, `StandaloneMission`, `ScenarioLogic`, `Simulation` (scenario = simulated mission + verdict), `StandaloneSimulation` (a simulation and its world, headless), `RunReport`, `Play` (`playRun`, `playExperiment`, `playFactory`: the loops of robotik-run) |
| `Simulation/Scenario/` | `World`, `Scenario`, `Experiment`, `Assertions`, `Trajectory`, `PackagePath`, `FileRole` |
| `Simulation/Package/Plugin/` | `PluginABI.h` (C border), `PluginAPI.hpp` (C++ helper), `PluginCatalog`, `PluginSession`, `PluginManager`, `PluginHost` |

## 🔄 Update the includes of a plugin

Keep the `RobotIK/` prefix. Use the same paths for the public headers under `include/` and the implementation under `src/`.

| Former path | Current path |
|-------------|--------------|
| `Backends/`, `Cell/` | `Simulation/Backends/`, `Simulation/Cell/` |
| `Sim/Assets/`, `Sim/Config.hpp` | `Simulation/Assets/`, `Simulation/Config/ConfigNode.hpp` |
| Other files in `Sim/` | `Simulation/Scene/` |
| `Package/Faults.hpp` | `Simulation/Faults/Faults.hpp` |
| `Package/Story/`, `Package/Learning/`, `Package/Scenario/` | `Simulation/Story/`, `Simulation/Learning/`, `Simulation/Scenario/` |
| Other files in `Package/` | `Simulation/Package/` |

A plugin now includes `RobotIK/Simulation/Package/Plugin/PluginAPI.hpp`. Rebuild it with the same RobotIK build as the host.
