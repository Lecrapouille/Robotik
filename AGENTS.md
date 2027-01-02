# AGENTS.md — context for coding agents

RobotIK: C++20 library to write a robot mission once and run it in a 3D
simulator, headless (CI), in RL environments, and later on hardware. It glues
MuJoCo (physics), Pinocchio (kinematics), Compages (ECS world + rendering),
BlackThorn (behavior trees) and Kairos (PDDL planner). Linux first; macOS
and Windows build in the CI, without ONNX nor offscreen OpenGL. Plain `make`
(no CMake).

Read only what the task needs. Load a skill instead of reading the docs:

| Task | Skill (`.claude/skills/`) | Long doc |
|------|---------------------------|----------|
| Create / change a plugin (C++ + manifest) | `robotik-plugin` | doc/tutorials/04-your-first-plugin.md |
| Write world / scenario / experiment YAML, assertions | `robotik-scenario` | doc/guides/design-a-scenario.md, doc/reference/04-scenario-file.md, 02-world-file.md, 03-asset-packs.md, 05-behavior-tree-file.md, .roadmaps/ROADMAP-SCENARIOS.md (families of runs) |
| Make people (actors) move and talk in a scenario | `robotik-scenario` | doc/reference/07-story-file.md, .roadmaps/ROADMAP-HRI.md |
| Write a skill, a behavior tree, handle faults | `robotik-skill` | doc/concepts/07-skills-and-behavior-trees.md |
| Choose between a skill, a tree, a rule, a role or the language model | — | doc/concepts/14-which-piece-for-which-job.md |
| Arm motion: trajectories, IK, collisions, path planning | — | .roadmaps/ROADMAP-MOTION.md |
| Mobile bases: wheel equations, odometry, locomotion fidelity | — | doc/case-studies/holonomic-grid.md, .roadmaps/ROADMAP-MOBILITY.md |
| Plan from a PDDL goal (domain, observers, bindings) | `robotik-skill` | doc/concepts/08-pddl-planner.md |
| People talk to the robot: language model, dialog tools, `dialog:` | `robotik-scenario` | doc/concepts/09-talking-to-the-robot.md |
| Change the simulator interface (panels, layouts, scenario editor) | `robotik-simulator` | doc/tutorials/01-getting-started.md |
| Edit the documentation | `robotik-docs` | doc/README.md |
| Write an app in C++ without YAML (Robot or Mission layer) | — | doc/tutorials/02-four-small-programs.md |
| Set up a real robot without YAML (C++ generated in the build) | — | doc/guides/compile-a-robot.md |
| Errors of the encoders, serial number of a machine | — | doc/guides/calibrate-a-robot.md |
| Find a class or method | — | doc/reference/api/README.md |
| Say what a robot is for, without steps (`mission:`, role, agenda) | `robotik-scenario` | doc/concepts/13-roles.md, doc/roadmap-missions.md |
| A word you do not know | — | doc/reference/glossary.md |
| Change the core | — | doc/architecture/README.md; how a mission decides: doc/architecture/16-how-a-mission-decides.md |
| Code in the control cycle, a motor driver, real time, allocations | `robotik-plugin` (Real-time design) | doc/architecture/14-the-real-time-core.md, .roadmaps/ROADMAP-TEMPS-REEL.md |
| A Python check script or a diagram | `robotik-docs` | doc/tools/README.md |

## Layout

Layers, each usable without the ones above (`make check-layers`
compiles every file alone where only the layers it depends on exist, so an
include upwards is "file not found"). Cell and Autonomy sit side by side on
Robot and do not see each other: Autonomy (skills, beliefs, plans) is
compiled without `Simulation/` and `Robot/RobotRuntime.hpp`, so it
cannot call the truth nor reach the simulator. Mission (the job of a
`RoboticCell`) sees Robot and Autonomy, never Cell, Sim nor Backends: it runs
the same on real robots. Keep one final `Mission` borrowing a `RoboticCell&`.
The application activates and steps the cell. `Simulation` owns a `SimulatedCell`
and a `Mission`, plus story, faults, scenario logic and verdict. Use `setup(Mission&)`
for portable behavior and `setup(Simulation&)` for world configuration. Robot and
Backends do not see each other either. Four shared libraries follow the
layers, one folder of `src/` each (`src/libraries.mk` + one `.mk` per library,
linked with `--no-undefined`):
librobotik-runtime (Common, Hal, Robot: what runs on the robot; needs Pinocchio,
no MuJoCo, no Compages World, no YAML), librobotik-autonomy (Autonomy, Mission)
and librobotik-simulation (Backends, Sim, Cell, Package), which the hosts,
the plugins and the tests link. librobotik-viewer (Viewer, the highest
layer: `RenderedScene`, the view drawn by the Compages renderer that attaches to a `SceneFeed`,
and `RenderedCamera`) is the only one with OpenGL; no other layer, and not
librobotik-c, includes or links it. `make rt-witness` links a small program
with librobotik-runtime alone, and a mission with librobotik-autonomy and
librobotik-runtime, and refuses OpenGL or Compages renderer symbols below the
viewer. Words: doc/reference/glossary.md.

```text
                Viewer                viewer = Viewer (OpenGL)
                  |
                Package
                /    \
            Cell    Mission           autonomy = Mission, Autonomy
              |        |
              |     Autonomy
              |        |
             Sim       |              simulation = Package, Cell, Sim, Backends
            /   \      |
     Backends    Robot                runtime = Robot, Hal, Common
            \    /
     Common < Hal

include/RobotIK/<Layer>/...  public headers, `"RobotIK/<Layer>/x.hpp"`: a move of the sources never changes them
src/<library>/...  implementation and private headers, `"runtime/Common/Text.hpp"` (path from src/; same folder: the name
             alone), seen by the libraries and the tests only: the libraries export include/ alone
             runtime/{Common,Hal,Robot}  autonomy/ (= Autonomy) + autonomy/Mission/  simulation/ (= Simulation)  viewer/ (= Viewer)
             each folder has a README.md + architecture.svg (doc/tools/header_diagrams.py), as include/RobotIK/ and apps/, extensions/, bindings/c/
             a new folder: `LIBRARIES` and `FOLDERS` of tests/scripts/check_layers.py
  Common/   Math (units, Pose, from Compages), Result (+ROBOTIK_TRY), Signal,
            Random (Seed), Version,
            PeriodicThread (a work at a fixed period, in its thread), LatestValue (between two threads, no lock),
            Condition (compiled PDDL-like conditions; `makeQuery`, `askQuery`), Metrics,
            Text (private: joined, choiceOf, jsonText, closestWord: no other copy),
            Status, TreeTypes (tree types without BlackThorn)
            Mobility/ (WheelLayout: wheel table of a mobile base, speeds <->
            base velocity, least squares odometry; integrate: exact arc)
            Estimation/ (ConstantVelocityAxis: one axis of a Kalman filter,
            predict/correct/mahalanobis; PersonTracker keeps one per floor
            axis; Existence: filtered confidence with a hysteresis, weigh;
            Beliefs::Tracking uses both: perception.tracking (true or
            { range, smallest_size }), WorldObject::kind (class) matches a
            class detection, (confirmed o) (visible o) (located o), track.*)
  Hal/      what a backend implements and sees: RobotBackend, RobotIo (joint
            commands in, measures out), PhysicsWorld (simulation only),
            JointTypes, Measurements, ToolMount, Clock, Pacer
  Robot/    the robots: Robot, RobotRuntime, ThreadedBackend (a driver in its
            own thread), RoboticCell (robots, resources,
            devices `devices()`, clock, order of a step: the cell of real
            robots; `mount`: a robot on a link of another, world `attach:`),
            JointSet (SoA), LinkRef, Calibration (offsets of the encoders of one machine + serial, a text file without YAML; applied in `RobotIo`: a driver sees encoder values, the robot model positions; `RobotBackend::identity` checked by `activate`), Urdf (a model as a text: a file read, or one the program holds),
            Devices, Resources, Actuators, RobotSetup (posture, joint limits, `ActuatorDesc`s as data; `configure`), TeachPendant, Trajectory (waypoints), TrajectoryPlayer, Sensors/,
            Mobility/ (MobileBase: the wheels of a mobile base as one actuator,
            `type: mobile_base`, drive(velocity) over Common/Mobility/WheelLayout;
            WheelOdometry: wheels -> estimated BaseState for estimateBase;
            MobileManipulator: whole-body control, track(target, base, q) ->
            base velocity + joint speeds, weighted least squares, no allocation;
            Kinematics::frameJacobian for the arm columns),
            Motion/ (planned moves: MotionLimits, Motion, planJointMove, planLinearMove, MotionPlayer, JointMover (no table, memory taken once), LinePlanner (straight lines in another thread, real robots);
            only src/runtime/Robot/Motion/Ruckig/ includes Ruckig),
            Kinematics (Pinocchio)
  Autonomy/ what decides: Context (CellContext, RobotContext), Beliefs,
            Skills/ (Skill, CellSkill (two SkillBase), SkillScheduler (one skill for every object: `add({ .name = "Grasp(?o)" }, maker)`,
            `obtain`, `serves`), ObjectSkills (Detect, Above, Grasp, Release, addGripperSkills), SkillNodes),
            Perception/ (CameraDetector, PersonTracker), Planning/ (Pddl,
            PlannerSpec (KnowledgeSpec: domain, facts, rules; PlannerSpec: how it searches), PlanningDomain,
            Observers (isHolding, isHandEmpty, isInside, isSeen), Knowledge (is a fact true now: observer, `derive`, rules of a file, `:derived`,
            told and given facts; `evaluate`, `query`, `check`: ask it, never read the observers yourself),
            InferenceEngine (a rule language), PlanExecutor, PlanTypes; private in
            src/: PlanningEngine, PlanGraph, Backchaining, Kairos/), Agents/
            (Agent, AgentObservation), Dialog/ (DialogTools,
            Conversation, LanguageModel: a person talks, a model fills a form)
  Mission/  the job of a cell, on real robots or simulated: MissionLogic (C++ code of each step), MissionSpec (data:
            controller, perception, dialog), Mission (on a RoboticCell&: step
            loop, start(), controllers, scheduler, beliefs, cameras; goals: `submit`, `cancel`, `goalState`, the only way
            to give one; what an interface shows: `diagnostics()`; hooks a simulation overrides), MissionDialog (microphone, model, speaker),
            RoleSpec + Agenda (`mission:`: goals, serve, keep, rest; no steps: the
            mission plans, asks a person when no plan is left, goes back);
            private MethodRunner (makes and runs ONE method: tree, plan or
            GRAFCET; pause, drop, reset; owns the one PlanExecutor),
            Inquiry (which question is worth asking: supposes the answers, then plans), RoleCheck (the role against the domain, at start), CameraFeed (pictures of a step -> detectors -> beliefs),
            MissionQueries (`(believed ...)`, `(skill_succeeded ...)`),
            StandardSkills (Home, Stop);
            private Supervisor (over MethodRunner: which goal, which method;
            Recipe = a tree or a GRAFCET + the goal it `achieves`, then the
            planner; each try is an Attempt; `keep:` goals that must stay true,
            one object at a time, least `PlanningDomain::estimate` first);
            private TreeFile (loads x.bt.yaml, keys `Detect(${object})`)
  Simulation/
    Backends/ engines (Mujoco, External, Kinematic: KinematicJoints for a robot
              carried by such a base, KinematicBase: a mobile base without
              physics, wheels with a delay; the cell plugs it from
              scenario physics.locomotion: ideal | kinematic; dynamic: Mujoco adds
              passive rollers from the wheel table, ChainOptions::rollers), only Common and Hal
    Scene/    RobotScene, SceneFeed (what a view attaches to: world, steps, cameras waiting
              for pictures; no view known), RobotScene, Components/ (ECS: the look as data)
    Assets/   asset packs, resolver
    Config/   ConfigNode (editable YAML tree, the only YAML reader)
    Cell/     CellDesc, SimulatedCell (RoboticCell with objects, physics, scenes,
              truth and world queries), SimulatedCell, Grasp/
    Story/    actors, events, actions (`move_object`: somebody moves an object) and queries
    Faults/   fault injection
    Learning/ RL environments: SimulationEnvironment (three parts), openScenarioEnvironment
              (a scenario file + conditions, behind rk_pool_open), EnvironmentPool (finalObservation: before the restart)
    Scenario/ World, Scenario, Experiment, FactoryFile, Assertions,
              Trajectory, PackagePath, FileRole
    Package/  Simulation (cell, mission and verdict),
              ScenarioLogic,
              Simulation, RunReport, Factory, Play (playRun, playExperiment,
              playFactory, openScenario, writeTrace: the loops of robotik-run), Plugin/ (PluginABI.h,
              PluginAPI.hpp, catalog, session)
  Viewer/   RenderedScene (a Compages Scene on a world: light, floor, view
            camera, meshes, people; attach(SceneFeed&) any time, detach(), update(),
            render(), takePicture(); a step uses no GPU but the robot cameras),
            Viewer (GLFW window, orbit camera, no ImGui, a grid of tiles), OffscreenGpu (EGL),
            Mosaic (one RenderedScene per tile: the first copies of a pool side by side),
            path of a frame (`RenderedScene::setTrail`, filled on `SceneFeed::stepped` after each step) and marks,
            RenderedCamera (pictures of a robot camera)
apps/sim/  robotik-sim (ImGui host over librobotik-viewer; --headless = robotik-run): App, MainLoop, Panels/, Views/, Workspace/, Display/, UI/, web/
apps/run/  robotik-run (CLI host)
apps/host/  robotik-host, shared by the hosts: command line and printing of the headless run (its loops: Package/Play.hpp),
             TCP socket of another simulator (--external)
apps/gen/  robotik-gen: writes the C++ that sets up a robot (`robots::<id>::configure`, `URDF`, the model as a text without shapes for `Urdf`, `Joints` + `bind(joints)`, one typed handle per joint, `View` + `view(robot)`, one method per joint (`robotik::Axis`, `aliases:` of the world), per device and per link (`robotik::Frame`), `Posture`, `hardware()` (`hardware:` of the world: `HardwareProfile`, checked by `activate` on a real robot), and `create(cell, driver)`, and `View::Source`, read by `robotik::simulate<View>(setup)` of RobotScene.hpp for one robot; `View::poseAt(link, posture)` and its opposite `postureAt(link, pose, near)`) from its world file, during the build;
             the text is `writeRobotSource` (Simulation/Cell/RobotSource.hpp), make rule `ROBOTIK_GENERATE` (gen.mk; the files of a robot come from `EntityDesc::files`, written in a `.d`: a new file read for an entity goes there). No second YAML reader:
             it starts from `loadWorld`. `--cell` (`writeCellSource`, rule `ROBOTIK_GENERATE_CELL`) writes all the robots of a world in `cells::<id>`: `View` (a field per robot), `Drivers`, `create(cell, drivers)`, `objects::`, opened by `robotik::simulate<cells::x::View>()` of Package/Simulation.hpp. It writes data (`RobotSetup`), no logic: `configure` of Robot/RobotSetup.hpp is the only place that builds an actuator, for the cell too: it checks all (`checkSetup`), then applies all (a new kind: its struct with its WORD, and its function in `configure`, `checkSetup` and RobotSource.cpp: the compiler asks for them; its keys in World.cpp); a sensor is built by `addSensor(runtime, SensorDesc)` alone, a new field of a sensor goes in `sensorText` (RobotSource.cpp)
extensions/llm-http/  robotik-llm-http (shared, desktop): language models over HTTP, `addHttpLanguageModels()` in the
             hosts' main; a plugin never picks the transport (`addLanguageModelProvider`, LanguageModel.hpp)
extensions/prolog/  robotik-prolog (shared, desktop, only when `pkg-config swipl` answers: `ROBOTIK_PROLOG` in prolog.mk,
             `ROBOTIK_HAS_PROLOG` in C++): `addPrologRules()` in the hosts' main reads `rules: x.pl`; three values by
             tabling and `undefined/0` (PrologProgram.hpp); one module and one thread per mission; no `->` nor `findall`
extensions/onnx/  headers on ONNX Runtime (`#include "onnx/YoloxDetector.hpp"`, `robotik::onnx`): PolicyRuntime, PolicySkills (StandSkill),
             OnnxVision + YoloxDetector (any COCO kind: people in Reception, cups in HumanoidWalk); a plugin asks for them in its
             `.mk`: `$(eval $(ROBOTIK_ONNX))` + `DEPENDS := robotik-onnx onnxruntime`. The network of one robot stays in its plugin
             (demos/HumanoidWalk/src/LimxWalk.hpp). No shared folder between demos: what two of them need is core or extension
bindings/c/  robotik-c (shared, desktop): the C interface `robotik_c.h` (`rk_*`, opaque handles, RK_ERROR +
             `rk_last_error`, no exception crosses it) over RobotScene/Simulation and EnvironmentPool;
             loaded by PyRobotIK with ctypes; a change of a function raises RK_API_VERSION; tests in tests/CApi;
             the opens take an `rk_view_maker` (NULL: headless; `rk_pool_open` shows its first `p_shown` copies); `rk_run` plays a scenario as robotik-run
             (playRun) and returns the --report JSON; it registers the HTTP language models (robotik-llm-http). robotik-viewer-c (`robotik_viewer_c.h`, `rkv_*`,
             own error `rkv_last_error`) over librobotik-viewer: window or EGL context, the maker, draw, picture, path of a tool (`rkv_trail`) and marks
demos/<Name>/  a demo plugin: plugin.yaml, <Name>.mk, src/, worlds/, scenarios/, experiments/, factories/, data/
doc/tutorials/HelloWorld/  the tutorial plugin (read by tutorials 3-6)
demos/plugin.mk  shared plugin build recipe        data/packs/<id>/  asset packs (URDF)
doc/examples/  small programs over the libraries, run by `make check-examples` (robotik-example-view: a window, not run);
             a lesson is a `static int example()` called by `lesson::run` (Lesson.hpp); an invented machine goes in doc/examples/common/; its robot is a world of doc/examples/robots/,
             its header a `ROBOTIK_LESSON_ROBOT` row of examples.mk, read as `"generated/robots/X.hpp"` (what robotik-gen writes is in `$(GEN_DIR)/generated/`); a new lesson goes in examples.mk, the Makefile and README.md
tests/       GoogleTest; tests/Plugin uses doc/tutorials/HelloWorld as fixture
external/    third-party sources (do not edit)      build/  outputs (generated)
external/cmake/  CMake superbuild of MuJoCo + Pinocchio (+Eigen, Boost, urdfdom), desktop and Emscripten;
             `make forge` takes them from conda-forge in external/forge instead (faster, used when present)
```

Plugins: HelloWorld (tutorial + test fixture), Chatbot (tutorial: a
language model answers and calls dialog tools; HTTP models in
extensions/llm-http/, linked by the hosts), Sorter (tutorial 13: planner, rule in Prolog, dialog, 20 lines of C++; the shortest
example of a mission), PickAndPlace (reference: BT,
faults, RL scenario), Painter, LineFollower (+ grid_* scenarios: Mecanum/Kiwi
holonomic bases, Grid goal panel, an arm on the base (attach), grid_reach:
whole-body reach), FlyBrain, HumanoidWalk (ONNX policy; serve_coffee: PDDL;
serve_coffee_vision: the head camera finds the cups),
DualArm (two robots, parallel and temporal PDDL plans), MicroDuck (a small
walking robot pushing a box in a room, ONNX policy), Reception (people
played by a story in the hall of a reception robot; the robot looks at,
greets and answers them: reactive tree, people tracker, YOLOX/YuNet/SFace
on ONNX, speaker and microphone; see .roadmaps/ROADMAP-HRI.md), FactoryLine (two
stations joined by a belt: a factory file, doc/concepts/11-cells-and-factories.md),
TidyRoom (a Mecanum base with an arm keeps a room tidy: `mission.keep`,
estimate, a question, a child who undoes the work; `tidy` is a :derived rule;
tidy_by_kind: a rule in Prolog, needs SWI-Prolog),
Webcam (tutorial: a real USB camera, `UsbCamera` frame source on OpenCV, YuNet
finds a face; `watch`: a world without robot, the camera in `cell:`; `look`: the
simulated arm looks at the face).

## Commands

```bash
make                         # core, hosts, the plugins of PLUGINS
make <target>                # one plugin; stages build/linux-gcc-debug/lib/robotik/plugins/<Name>/
make check                   # builds and runs build/linux-gcc-debug/bin/RobotIK-tests
make check-layers            # compiler: no include upwards; Autonomy sees neither Cell, Backends, Sim nor RobotRuntime.hpp
make check-no-exceptions     # every source and public header of robotik-runtime compiles with -fno-exceptions; no source of it calls raise
make rt-witness              # a motor program linked with librobotik-runtime alone (0 allocation per step, sensors too); a mission with autonomy + runtime; a learning environment + Agent (0 allocation per step)
make check-demos             # every scenario of the built plugins, headless (DEMOS="TidyRoom DualArm": only those)
make check-links             # every relative link of the Markdown files resolves
make check-asan              # tests with ASan (+UBSan if it links: SANITIZER=auto), then in a random order
make check-valgrind          # = make memcheck: tests under valgrind (values read before written)
./build/linux-gcc-debug/bin/RobotIK-tests --gtest_filter='Plugin*'
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/<Name>/scenarios/<s>.scenario.yaml [--seed N] [--trace] [--report r.json] [--real-time [factor]]
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/FactoryLine/factories/line.factory.yaml   # a factory: no --seed, no --report
./build/linux-gcc-debug/bin/robotik-sim --headless <same arguments as robotik-run>   # same run, same exit code
./build/linux-gcc-debug/bin/robotik-run <s>.scenario.yaml --check            # GRAFCET: can it block? (no run; exit 2 if it can)
./build/linux-gcc-debug/bin/robotik-run <s>.scenario.yaml --flowshop g.json  # cycle time, critical circuit, event graph
```

Headless exit code: 0 pass, 2 a run failed, 1 load error. `make` copies
`worlds/ scenarios/ controllers/ experiments/ factories/ data/` over `build/linux-gcc-debug/lib/robotik/plugins/<Name>/`: edit
sources, not `build/`. Third parties are MyMakefile 3 targets: the core
ones in `external/external.mk` (Compages, BlackThorn
read by their `.mk` files), a plugin's own in its `<Name>.mk`; their commits
are in `external/versions.lock`. `PLUGINS` (root `Makefile`) lists the plugins
built; `PLUGIN_DIRS` (default `demos doc/tutorials`) the folders of their
sources. At run time the hosts find the built packages with
`ROBOTIK_PLUGINS` (folders separated by `:`), then `lib/robotik/plugins`.

## Rules that are easy to break

- No `#if` nor `#define` in the code, above all in librobotik-runtime. What depends
  on the system (Windows, macOS, web page) is a function of `Common/Os.hpp`,
  written in `Common/Os.cpp` alone; a number is a `static constexpr`; a macro
  a third party wants goes in the `.mk`. Left on purpose: `ROBOTIK_TRY*`
  (Result.hpp) and `Common/Raise.hpp` (compiled without exceptions).

- Every new design asks: does it run at every control period? If yes:
  no allocation, no search by name, no exception, no lock, no
  `std::function` in the cycle; memory and handles before `activate`
  (`prepare`, `setup`, constructor); output into the caller's `std::span`;
  failures as a status or `health()`. If no, the `@par Contract` says
  when it runs. Check with `make rt-witness` (the CI runs it, with
  `check-layers` and `check-no-exceptions`). Rules: `robotik-plugin` skill, "Real-time design";
  why: doc/architecture/14-the-real-time-core.md.

- The core and the hosts stay agnostic of the demos: no demo object, joint,
  tool or task in `src/`, `include/`, `apps/`. The demos
  prove RobotIK fits any robot project. Known leaks and the rule:
  `robotik-plugin` skill, "Core stays agnostic". Report a new leak.

- Skills see only `RobotContext` (robot API + `Beliefs` beliefs). Never
  give them ground truth (`SimulatedCell::requirePose/requireQuery`); that is for metrics,
  assertions, RL reward. `RobotRuntime` (own header) owns the `Robot` of
  the skills (composition, `friend`, not a base class) and alone holds the
  backend, the `PhysicsWorld`, the true base and the writable sensors and
  kinematics. It has no ECS world: `RobotScene` (sim side, `scene(runtime)`
  on the cell) draws it. Use `RobotScene::step` or `SimulatedCell::step`
  to update the scene. The sensors of `Robot` are read only, `RobotContext::robots` is `Robot const*`,
  and `JointSet` knows no entity (checked in
  `tests/Robot/TestSkillAccess.cpp`). `Autonomy/` is compiled without
  `RobotRuntime.hpp`. A vacuum cup measures
  `isHolding()`; what it holds is the `label` the grasp skill wrote (the
  entity is truth: `SimulatedCell::held`). What is measured is written by
  the runtime only (`RobotIo::measureJoint`, `measureBase`,
  faults, `addSensor`, `addActuator`). Devices and the backend are added
  while the runtime is `CONFIGURED` (a logic's `setup`, before
  `SimulatedCell::activate`); later they throw
  `std::logic_error`. After `activate`, a step of a robot without sensors
  allocates nothing (`make rt-witness`).
  `Robot::base()` is the estimated base (`localization: truth` copies the
  true one, a mock); sensors and truth queries use `trueBase()`. A scenario may choose to feed beliefs from the
  truth (`perception.fidelity: truth | noisy_truth`, per object): it is a
  mock of the detectors, done by the `Simulation` and written in the run report,
  never by a skill.
- File names carry their role: `x.world.yaml`, `x.robot.yaml`, `x.scenario.yaml`,
  `x.rl.yaml`, `x.bt.yaml`, `x.domain.pddl`, `x.trajectory.yaml`,
  `x.story.yaml`, `x.experiment.yaml`, `x.factory.yaml`, `x.regressions.yaml`,
  `x.grafcet.json`, `x.mission.yaml` (role of the robots, scenario key `mission:`), `x.llm.yaml` (in data/llms/ or ~/.config/robotik/llms/, chosen by name:
  `dialog.model`, `--llm`, Model list of the Conversation panel), `x.dialog_script.yaml`
  (doc/concepts/02-worlds-scenarios-experiments.md).
  id = name without `.yaml` and `.scenario`, other dots → `_`
  (`pick.rl.yaml` → `pick_rl`).
- Paths in world/scenario/experiment YAML start at the package root (folder
  of `plugin.yaml`): `world: worlds/arm.world.yaml`. `..` and symlinks are allowed
  but the canonical path must stay in the package; absolute paths are
  refused (`PackagePath.hpp`).
- Files named inside a URDF (`<mesh filename>`, `<texture filename>`): a path
  relative to the URDF, or `asset://<pack>/p`, `package://<name>/p` (pack with
  `ros_package: <name>` or id, then ROS layouts), `plugin://p`, `user://p`
  (`$XDG_DATA_HOME/robotik`; write only, never needed by a scenario).
  `AssetResolver::prepareModel` resolves them once at world load (and in
  `RobotScene::open`) into a copy with absolute paths: MuJoCo, Pinocchio
  and Compages never see a scheme (Compages refuses one). Do not resolve mesh
  names anywhere else (doc/reference/03-asset-packs.md).
- A library used by one plugin goes in `dependencies:` of its `plugin.yaml`
  (`system:` pkg-config names, `thirdparties:` `{ repo, license, description }`;
  the license is required for the credits) and is built by a rule of its
  Makefile (`PLUGIN_REQUIRES`, `PLUGIN_DEPENDS`, see
  `demos/plugin.mk`), not in the core manifest nor in `plugin.yaml`.
- Plugins publish metrics (`ScenarioLogic::measure`); verdicts live in scenario
  YAML assertions. No pass/fail logic in C++.
- Conditions and planner literals use the PDDL notation: `(< time 30)`,
  `(inside red_cube box)`. They are compiled at load (Common/Condition.hpp):
  a typo is a load error. From C++, ask `cell.requireQuery("inside", {a, b})`,
  never build a condition string; add a query with `SimulatedCell::addQuery`
  (the truth) — the mission adds the queries on skills, beliefs and story.
- A step of the scenario logic has three sides, kept apart by the types: `act(RobotContext&)`
  commands from the robot and its beliefs (no truth), `simulate(SimulatedCell&)` is
  what the world does by itself (sim only, no skill nor belief there),
  `observe(Simulation const&)` reads the truth for metrics on `cell()` (a const
  mission commands nothing: `skills()`, `cell().robot()`, `cell().runtime()`
  are read only). `setup(Simulation&)` and `reset(Simulation&)` build;
  the scenario parameters are `parameters()`. `cell().robot()`
  is what a skill sees, `cell().runtime()` what runs it (true base, backend,
  entities).
- `ScenarioLogic::status` ends a run only when the scenario has no behavior tree
  and no planner.
- Several robots in a world share one physics, one `ResourceManager`, one
  `SkillScheduler` and the beliefs: a device belongs to its robot, its
  resource is `<robot>.<device>` (`left.arm`; short name accepted when
  unique), C++ reserves `devices.resource(device)`;
  `SkillSpec::robot` says which robot a skill drives; with several
  robots the beliefs are in the world frame (`beliefFrame(mission)`), a
  robot alone keeps its base frame unless the scenario writes
  `perception.frame: world` (a robot that walks and sees); a skill calls
  `toBase(context, p)`, `isInBaseFrame(context)` tells the frame. No
  robot is implicit: `requireRobot(id)` / `findRobot(id)` (`requireRuntime`,
  `findRuntime`); `robot()`, `runtime()`, `requireContext()`, `onlyRobot(desc)`
  throw with several robots. A device: `robot.requireSensor<T>(name)`,
  `requireActuator<T>(name)` (`find...` for a name read in a file).
  `ScenarioLogic::act`/`status` run once per robot; the planner, tree
  conditions and observers read `Mission::cellContext()` (`CellContext`:
  beliefs, time, `robots` = every robot, `devices`; no robot: `onlyRobot(context)`
  throws with several). A skill that drives no robot (a belt) derives from
  `CellSkill` (empty `robot`, no precondition). A device fixed to the cell
  (world `cell:` section: cameras, range, microphones, speakers) is
  `cell.<device>`, held by a joint-less robot `SimulatedCell::devices()`
  that is not in `robots()`. A world may have no robot when `cell:` has a device: the
  devices then host the physics and the clock, `act`/`status` run once with
  them as robot (id `cell`), `SimulatedCell::robot()` throws.
- A factory (`x.factory.yaml`, `Simulation/Package/Factory.hpp`) runs several cells (one
  scenario each, own physics) on one clock, joined by buffers. It writes
  `(memory parts_waiting)` / `(memory output_room)` in each cell's beliefs; a
  cell logic publishes the counters `factory.parts_in` / `factory.parts_out`.
  The factory never reads the truth of a cell. Not in the simulator.
- `RobotBackend` (`Hal/`) is the hardware abstraction layer of one robot
  (`attach`, `reset`, `write`, `standBy`, `read`, `time`, `health`); a simulator also
  is a `PhysicsWorld`, advanced once per period by the cell (`advance`)
  between the writes and the reads of all robots. It sees a `RobotIo`, a
  non-virtual view on the joint arrays of the robot (names, commands,
  `control(dt)` for the joint loops, measures to write), never
  `RobotRuntime`: a backend lives in `Simulation/Backends/`, beside Robot (a
  hardware driver may then go in librobotik-runtime).
- A thread on hardware is a `Common/PeriodicThread.hpp`: one per rhythm, never
  one per device, and no other class that sleeps in a loop. The motors:
  `Robot/ThreadedBackend.hpp`, a backend around the driver. Exchange by
  `Common/LatestValue.hpp`. Never in a simulation: one thread, one clock, a
  run stays the same.
- One clock per mission (`Hal/Clock.hpp`): `SimulatedCell::time()`, the
  contexts, the trees and the planner read it. By default a
  `SimulatedClock` that follows the physics; `SimulatedCell::useClock` gives
  another one (a `SteadyClock` on hardware). Never ask `std::chrono` in a
  decision. The host chooses the pace (`Hal/Pacer.hpp`: as fast as possible,
  real time times a factor, hardware).
  What only a simulator does (rays, contacts, body poses, welds) is
  `PhysicsWorld`, null on hardware (`RobotRuntime::physics`). A driver
  reports a lost link with `health()`, never an exception in `step`; one
  motor in fault with `RobotIo::measureFault` in `read` (only its narrowest
  actuator fails, `FaultCause::MOTOR`; `RoboticCell::describeFaults` for a person).
- Devices of a type: `sensors.each<Camera>()`, no loop with `dynamic_cast`.
- Start: one word, `activate()`, a `Result`, on `RobotRuntime`, `RoboticCell`
  (all the robots or none) and `SimulatedCell` (builds the physics first).
  A real robot (`!RobotRuntime::isSimulated()`: backend neither a `PhysicsWorld` nor `isSimulated()`) starts where
  it is: `activate` checks `identity`, reads without power (every joint measured, finite, inside its limits), powers,
  reads again and holds (`RobotRuntime::synchronize`), also when a lost link is back. On it, `reset`, `hold(posture)`,
  `placeJoint` and `setStartPose` throw while active. Home is a target to ask for. A lost
  link that is back moves nothing before `RoboticCell::acknowledge()` (a person, never a loop nor a skill), which makes the checks of the start again (`checkIdentity`, `holdWhereItIs`). One state says where it is: `RobotRuntime::Link` (UP, LOST, BLIND and REFUSED: `standBy`, never `write`, WAITING). Two doors give targets to a driver, `RobotRuntime::write` and `ThreadedBackend::cycle`: a new fault is handled there, tested on what the driver receives (`tests/Robot/TestRecoveryOutputs.cpp`). A measure becomes a target by `JointSet::holdMeasured` alone; a failed actuator calls `JointSet::stop`. A
  constructor leaves an object to activate; an `open` returns an active one
  (devices of a lone robot: `RobotScene::Setup::devices`). A step never
  activates: it answers `NOT_ACTIVE`.
- Who may command comes from a lease only: `WriterScope(lease)` (the scheduler),
  `SafetyScope` (private to `RobotRuntime`); outside a scope, only what nobody
  holds. The manager numbers the leases; a program that reserves an arm opens a
  scope to command it. Who holds: `skills().holder(resource)`.
- The parts of a step (`secure`, `write`, `read`, `sense`, `move`) are private in `RobotRuntime`: `RoboticCell` is a friend, the libraries and the tests use `src/runtime/Robot/RuntimeInternals.hpp`.
- One cycle: `RoboticCell::step`, not virtual. A simulated cell adds its world in
  `syncWorld` (before the sensors) and `updateWorld` (after). A robot of a cell
  never steps alone (`IN_CELL`); one physics per cell (`PhysicsWorld::shared`).
- A blocking loop reads its time with `RunClock` (Mission/Run.hpp): a stopped
  clock ends it.
- A skill finds its joints and links, and takes its memory, in `Skill::prepare(Robot const&)`: once, called by
  `SkillScheduler::add`; a child ticked by hand is prepared by its parent, or at its first tick. Then `reset` and `tick`
  of `Home`, `MoveJoint(s)`, `MoveTCP` allocate nothing (`make rt-witness`): they use `JointMover`, no table.
  `MoveLinear` never plans in a step of a real robot: it asks `RobotContext::planner` (`Robot/Motion/LinePlanner.hpp`, one per real robot, made by `Mission::start`: own thread, own copy of the model), at rest, and waits. In a simulation the planner is null and the first tick plans (a run stays the same). `plan(robot, start)` before the run replaces both: `not_at_start` if the arm is elsewhere, `not_planned` after `setGoal` without a planner.
- A tick that fails is stopped as a cancelled run (`cancel`, `stopping`).
- What needs longer than a step (a learned model, a server) never blocks `tick`:
  the pattern is `tests/Runtime/TestSlowModelSkill.cpp`.
- What a plugin returns is never dropped: `PluginSession` answers a `Result`,
  `Simulation::plug` starts it, `Simulation::step` updates it (no host writes
  that loop); a failure ends the run (`Outcome::PluginFailed`, `error()`).
- `Skill` and `CellSkill` are two kinds of `SkillBase`, side by side: no
  `dynamic_cast` between them; the scheduler gives both contexts.
- `MissionLogic` (Mission, hardware too): `setup(Mission&)`, `reset(Seed)`, `act`,
  `status`, called by `Mission`, which knows no scenario. `ScenarioLogic` derives
  from it and adds the world and the truth: its `setup(Simulation&)` and
  `reset(Simulation&, Seed)` are called after them, never instead.
- A picture has its own time and base (`CameraFrame::stamp`, `base`): place what
  it shows with them, never with the robot of now. One camera:
  `mission.perception("robot.camera")`, `mission.findDetections(camera)`.
- One way to give a goal: `Mission::submit` (a dialog, a scenario, a program; `run(goal, limit)` submits and waits). No other path to the planner.
- A `Goal` is literals; a variable `?cup` is any object, one in the whole goal, chosen by the planner; `Goal::now` says which one by what is true before (`resolve` in Resolution.hpp reasons and moves nothing; `Supervisor::chooseObjects` acts: one fits, or the robot looks (`PlanningDomain::look`), or a person is asked, or the goal fails with the names); a variable of `now` alone is never a choice (`findSubject`), and `now` without a choice is a condition to start (`NotNow`). The names of the variables change nothing. No PDDL text in it: `parseGoal` reads one, `toPddl` writes one. Another formula is a `:derived` rule.
- Typed goals (`Words.hpp`: `Entity`, `Predicate`, `any`, `now`, `&&`, `!`) build a `Goal`, nothing else; the domain file stays the source, `PlanningDomain::expect` compares. No C++ twin for the rules, the scenarios or the language model. Kairos gets texts only.
- An action is in the domain file (+ `bind`), or whole in C++ (`PlanningDomain::action`), never in both. The language model calls neither: it gets goals (`offer`), facts (`ask`), skills with a description and dialog tools.
- A skill commands only what it holds alone (`SkillSpec::resources`), even when the rest is free. Without resources, `add` asks `Skill::needs(robot)`: a skill that commands an actuator overrides it (narrowest guard of each joint). A command of an actuator starts with `checkWriter()`; its joints are guarded with `guard()` in `bind` (two actuators on one joint: their resources overlap). Add a new kind to `tests/Robot/TestActuatorRights.cpp`.
- A priority is a name of `robotik::priority` (`BACKGROUND` < `EXPRESSIVE` < `INTERACTION` < `TASK` < `OPERATOR` < `STOP`, urgent only): it says who asks. Several resources: a group (world `groups:`) and `requireAll`; a group is never a resource. Why a run waited or ended, in words: `describeReason` alone.
- `Stop` (a person) spares the skills with `cancellable = false`; `EmergencyStop` (the button) spares nothing. No motion after either: `Home` is asked for.
- `Mission::stop` cancels every `cancellable` skill from the next step, whoever asked for it; it never waits for a decision. The rights to end a run are in the scheduler alone (`cancel` of the author, preemption, `stopAll`, `cancelAll`): doc/architecture/09-skill-runs.md. `Mission::cancel` and the end of `run(goal, limit)` do not wait for a decision either.
- Every goal enters the agenda completed by `PlanExecutor::check` (types of its variables): `Mission::submit` for a person or a program, `checkRole` for `mission.goals` and `mission.rest`. No third way in.
- The name of a skill has one spelling, `Take(tea, kitchen)`: `toString(parseSkillCall(name))` before a comparison.
- One `Knowledge` per mission, made in `start()`; it does not need a planner (`controller.knowledge`).
- Value of a predicate: `Knowledge` alone computes it (`Mission::knowledge`):
  the planner, the role, `(believed ...)`, a GRAFCET input and the text given to
  the language model read it there. Several at once: `evaluate(span)`. A rule that an action
  changes is `:derived` in the domain (the planner computes it too); C++
  (`derive`) and Prolog give the planner the value of now only. Unknown is
  never false, through a rule too.
- A person asks, the same person is answered: `MissionDialog::speaker()`
  in a dialog tool, never the person the robot looks at.
- Plans run their independent steps together (`planner.parallel`, default
  true): the order comes from what each end of an action reads and changes,
  and from the resources of its skills. Do not add ordering in C++.
- Planner: the PDDL domain is the only place of actions and effects (no
  symbolic effects in C++); observers read beliefs, never the truth; only
  `src/autonomy/Planning/Kairos/` includes Kairos headers. An effect is
  done only when the beliefs show it (`verify: observed`: seen after the
  start of the step).
- Names must match: target `robotik_x` → `librobotik_x.so` =
  `library.entrypoint`; `plugin.id` = `describe().id`; scenario `id` in
  `plugin.yaml` = string tested in `Plugin::setup`. A scenario not listed in
  `plugin.yaml` is refused ("scenario is not in a plugin package").
- Nothing C++ crosses the plugin border except through `PluginAPI.hpp`; the
  C table carries the Simulation and the ScenarioLogic as `void*`, so a
  plugin loads only in the RobotIK build that made it (build id checked).
  Web page (`emmake make robotik-sim`): no dlopen; a plugin is a
  MyMakefile `module`, there object files linked into the page
  (`LINK_INTO`), registered by `ROBOTIK_EXPORT_PLUGIN`
  (`ROBOTIK_PLUGIN_LIBRARY`, `BuiltinPlugins.hpp`), its stage preloaded; no
  threads there. A plugin that cannot run in the page writes
  `EXCLUDE_OS := Emscripten` at the top of its `.mk` (no `WEB_PLUGINS`).
- The plugin does not own world entities; find them by id each time.
- SI units, z up; typed handles (`Revolute`, `Prismatic`, `Seconds`, `Radians`).
  A public API never takes nor returns a bare `double` for a physical
  quantity: `Seconds`, `Length`, `Radians`, `Vector3m`, `Vector3rad`
  (Common/Math.hpp), a `Revolute`/`Prismatic` handle when the unit depends
  on the joint (two overloads, not one `double`). Callers write
  `using namespace robotik::literals;` and `0.01_m`, `0.2_rad`, `2.0_s`.
  Plain numbers stay inside the implementation (`.value()` once at the top).
- The simulation knows no view: `ScenarioLogic::setup(Simulation&)`, no
  view parameter anywhere below Viewer. Put the look in the world as data
  (URDF links keep Compages `UrdfVisuals`, objects `ecs::Shape`, people
  `ecs::ActorLook` + `ecs::ActorState` (clip, shown) + `ecs::Speech`, ground
  `cell().paintGround` = `ecs::GroundPicture`, a sheet `cell().openCanvas` /
  `ink` = `ecs::Canvas`). The cell publishes a `SceneFeed` (`feed()`:
  world, frame, framing, time, signals `stepped`/`rendering`/`closing`, cameras
  waiting for pictures); `RenderedScene::attach(feed)` any time (before the
  first step or mid-run), `detach()` any time; a view outlives the simulation
  (detaches on `closing`). A view never changes a run: `perception.fidelity`
  decides if cameras are drawn (`sensed`: the feed lists them; `truth` /
  `noisy_truth`: never drawn). A camera given a source in `setup`
  (`Camera::setSource`: USB, procedural) is never drawn.
  `SimulatedCell::feedCameras` runs after the logic setup, before `activate`.
  A host attaches its view after the open, then `Simulation::checkPictures()`;
  each step throws the same error if a fed camera has no source (robotik-run:
  exit 1; a view that goes during the run stops it, never a blind run;
  `Mosaic` keeps a tile that leaves the grid as eyes while its run needs it).
  `perception.blind` is removed (load error).
  robotik-sim --headless draws offscreen (EGL).
  doc/concepts/12-simulated-and-real-sensors.md.
- Errors from files and user input are a `Result` (`ROBOTIK_TRY`,
  `ROBOTIK_TRY_ASSIGN`), never an exception: the YAML readers have no
  try/catch, `ConfigNode::read(where, { { "key", variable }, ... })` checks the
  keys and fills the variables, and returns a `Result`; `within(where, result)`
  says once where an error comes from.
  A mistake in the code (unknown joint name written in C++) throws, and the
  name says it: a lookup by a name written in C++ starts with `require`
  (`joints.requireRevolute("j")`, `robot.requireFramePose("tool0")`,
  `cell.requirePose("box")`, `cell.requireQuery(...)`); the handle version
  found once does not throw while it is valid (`robot.worldPose(link)`); a
  `LinkRef` used on another robot, or never found, throws
  `std::logic_error` (a mistake in the code, one integer compare). `add` refuses a
  duplicate name (`@throws`). `robotik::require(result)` takes a value
  where throwing is the way (a plugin method, a test).
- librobotik-runtime (Common, Hal, Robot) must compile with `-fno-exceptions`
  (`make check-no-exceptions`): its `.cpp` never `throw`, `try` nor call
  `raise`. A check for a mistake in the code is an `inline` header function
  calling `robotik::raise<E>(msg)` (Common/Raise.hpp: throws if the caller
  has exceptions, else prints and aborts); the `.cpp` uses `find*` and
  returns a status. A device that does not fit (unknown link): `Result<void>`
  from `Actuator::bind` / `Sensor::prepare`. Cycle virtuals are `noexcept`
  (backend `write`/`read`/`time`/`health`, `PhysicsWorld::advance` and its
  queries, `Sensor::sample`/`deliver`/`invalidate`, `simulate`, `capture`,
  `Actuator::disable`, `Clock::now`): overrides write `noexcept`.
  `Health::why` is a `char const*` owned by the backend (a literal). Still
  throwing, listed in .roadmaps/ROADMAP-TEMPS-REEL.md P9: URDF loading
  (`RobotModelFile.cpp`), Pinocchio (`Kinematics.cpp`), Ruckig.
- Plain structs are data: what acts on them is a free function
  (`satisfies(version, need)`, not `version.satisfies(need)`). Classes keep
  their methods. Events are `Signal`s (`SkillScheduler::changed`,
  `Simulation::ended`), not polling.
- Hot loops use handles found once (`Revolute`, `Prismatic`, `JointId`, `LinkRef`, `ResourceId`),
  never a name. One joint of a robot not known at the build: `robotik::axis<Radians>(joints, name)`. One joint is commanded by its `Axis` alone (a handle reads in `JointSet`, and commands nothing there): `JointSet` keeps the commands by index (loops, controllers), `Motor` gives `axis()`. Several joints: `bindJoints`, or `bind` of a generated header. A typed handle belongs to
  its robot (private index + 32-bit owner): another `JointSet`, or an empty handle, throws. Nobody builds
  one from an index: `requireRevolute(id)` checks the kind, a backend loop writes `measureJoint(id, q, v)`. A posture: `posture.set("joint", 0.3_rad)`.
  What the libraries alone do with the joints is in `src/runtime/Robot/JointInternals.hpp`. Measure before changing a storage
  (doc/architecture/13-fast-data.md, "Fast data").
- Only `Autonomy/Skills/SkillNodes.hpp` includes BlackThorn; other public
  headers name tree types with `TreeTypes.hpp` and answer `robotik::Status`
  (checked by the compiler in `tests/Common/TestHiddenBlackThorn.cpp`).
- BlackThorn `Timeout`/`Delay`/`Wait`/`Cooldown` read the clock of the
  mission (`bt::Tree::clock`, set by `Mission` and `PlanExecutor`). A tree built
  elsewhere keeps the wall clock unless you give it one.

## At the end of each request

Before the final answer, review what you changed against what was asked, then
end the answer with a table, one row per point of the request:

| | Point asked | What was done | What remains |
|---|-------------|---------------|--------------|
| ✅ | … | done and checked (how) | — |
| ⚠️ | … | partly done, or done but not checked | … |
| ❌ | … | not done, or done wrong | why, what to do |

After the table, give the next steps: the three most important things to do
next at most, each in one line with why, the first one first. Take them from
the roadmap of the subject (`doc/roadmap-missions.md`, or `.roadmaps/`, which
is local and not in git), and update this file in the same work: what is done moves to its table, what was found is added.

Judge whether each change goes the way the user asked, not only whether it
builds. Say what was not checked (a test not run, the simulator not opened)
instead of marking it ✅.

## Fewer things to learn

Before a new public class, look for the answer in this order:

- A function, when there is no state between two calls (`validate(trajectory)`).
- A plain struct, for a configuration. No builder nor factory class around it.
- A type nested in its class, when only that class uses it.
- Private code in `src/`, when a user never names it (`PerceptionMock`,
  `StoryTalk` behind `Simulation`).
- Inheritance only for a real replacement (a sensor, a backend, a skill). A class
  that only passes calls on to another one is removed.

One verb, one meaning: `load` reads data; `open` builds all and answers a
`Result`; `activate` / `deactivate` start and stop the equipment; `start` / `stop`
an activity; `step` makes one whole period pass; `update` is a local part of it;
`reset` goes back to the start of the owner. A change that simplifies does not
make `src/` and `include/` longer, comments and blank lines left out.

## Style

- `.clang-format` (Google based, braces on their own line, 4 spaces).
- Parameters `p_name`, members `m_name`, constants `UPPER_CASE`.
- Use a noun for a C++ read accessor (`robot.joints()`, `robot.sensors()`,
  `mission.cell()`). Do not add a `getXxx()` alias. Use `setXxx(value)` to
  write, `isXxx()` or `hasXxx()` for a test, `countXxx()` for a count,
  `findXxx()` for an optional lookup and `requireXxx()` for a required one.
  Keep verbs for actions and keep the spelling of third-party APIs.
  Nest a type used by one class in that class.
- A `RoboticCell` coordinates drivers, devices and resources. Use
  `Mission&` and `mission.cell()` for code that also runs on hardware.
  Only simulation code can use `SimulatedCell` and `Simulation`.
  Open the object directly with its static factory and keep the returned
  unique pointer alive. Do not add a wrapper for each factory.
- `friend` declarations go first in the class body, before `public:`, with
  no `private:` above them and a `//` comment that says why.
- Order of the public part of a class: types, constants and constructors
  first, then the methods from the most used to the least used (the main
  actions, then the rare ones), then the getters and setters last.
- Doxygen `//!` comments (`//!<` on the same line); class banners `// ****...`, method banners `// ----...`. File-local functions are `static`, with a `//!` comment.
- A public class answers why / when / how / guarantees / limits / why this
  choice, with an `@code` example from a test or a demo; docs follow the
  writing rules of the `robotik-docs` skill (Diátaxis kinds, ASD-STE100
  rules, no signs of machine writing).
- Frame each `//! @file` comment block with `// ` followed by 76 asterisks,
  immediately before and after the block. Leave one blank line between
  the closing banner and `#pragma once`.
- A header starts with `@file`: what it is for, in everyday words, then
  `@par Contract` (promises, expects, errors). Define a technical word or
  link doc/reference/glossary.md.
- Every source file starts with the SPDX header
  `GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial` (copy it from a neighbour).
- Commit subject: imperative sentence, no prefix (e.g. "Give sensors a
  measurement contract"). Docs: simple English for French readers.
