# 🏢 The layers

[⏫ Architecture](README.md)

Think of a building. The ground floor holds the floors above it, but it does not depend on them: people can live on the ground floor while the top floor is not built. RobotIK is cut in the same way. Each part, called a **layer**, uses only the layers below it. A project then takes the smallest part it needs: a program that moves one arm does not load the planner, and a test of a skill does not open a window. [Four small programs](../tutorials/02-four-small-programs.md) shows one program for each floor.

## 🧱 The floors, from the bottom

| Layer | In everyday words | Main classes | Library |
|-------|-------------------|--------------|---------|
| `Common` | tools for everyone: units, positions, errors, random numbers, conditions | `Pose`, `Seconds`, `Result`, `Seed`, `Condition`, `Signal` | runtime |
| `Hal` | the plug that a simulator or a hardware driver must fit (hardware abstraction layer): joint commands out, joint measures in, and what only a simulator can do | `RobotBackend`, `RobotIo`, `PhysicsWorld`, `Clock`, `Pacer` | runtime |
| `Robot` | the robots: joints, sensors, tools, planned moves, and the team of robots that run together | `Robot`, `RobotRuntime`, `RobotTeam`, `JointSet`, `Kinematics` | runtime |
| `Autonomy` | what decides: skills, beliefs, behavior trees, plans, dialog | `Skill`, `SkillScheduler`, `Beliefs`, `PlanExecutor`, `Conversation` | autonomy |
| `Mission` | a job: a team of robots and its autonomy, step by step, on real robots or simulated | `Mission`, `MissionSpec`, `MissionDialog` | autonomy |
| `Backends` | what fits the plug in a simulation: MuJoCo, or another simulator over a socket | `MujocoBackend`, `ExternalWorld` | simulation |
| `Sim` | one robot drawn in the 3D world, the asset packs, the YAML trees | `RobotScene`, `StandaloneRobot`, `AssetResolver`, `ConfigNode` | simulation |
| `Cell` | the simulated world: several robots, objects, and what is really true | `RoboticCell`, `CellDesc`, `GraspModel` | simulation |
| `Package` | the simulation of a job and its files: story, faults, scenarios, verdicts, plugins, learning | `SimulatedMission`, `Simulation`, `ScenarioLogic`, `PluginSession` | simulation |

`Sim`, `Cell` and `Package` are layers, not folders: their files are in `Simulation/` ([Source layout](15-source-layout.md) gives the folders).

![The layers from the top: Viewer on Package. Package combines Cell and Mission. Sim uses Backends and Robot. Autonomy uses Robot. Both Backends and Robot depend on Hal and Common.](images/layers.svg)

Read the diagram downwards: a line from an upper box to a lower box means that the upper layer may use the lower one. The blue boxes form `librobotik-simulation` and, at the top, `librobotik-viewer`; the green boxes form `librobotik-autonomy` (Mission, Autonomy) and `librobotik-runtime` (Robot, Hal, Common). What each library shows in its public headers, and what it hides: [The layers at a glance](README.md#-the-layers-at-a-glance).

## ↔ Three pairs that do not see each other

Some layers are on the same floor and must not see each other. Each pair protects one promise.

`Robot` and `Backends` do not see each other. A robot does not know which simulator or driver moves it. A backend gets a view of the joint arrays (`RobotIo`), never the robot class. So a motor driver can be written without the rest of RobotIK, and a robot can change its backend between two runs ([Backends](07-backends.md)).

`Cell` and `Autonomy` do not see each other. `Cell` knows the truth: where the cube really is. `Autonomy` decides, and a real robot never knows the truth, only what its sensors told it. If a skill could read the truth, it would work in simulation and fail on the real robot ([What a skill sees](06-what-a-skill-sees.md)).

`Cell` and `Mission` do not see each other. A `Mission` runs on a `RobotTeam`: the robots, their devices and their clock. On real robots, a program builds the team and the mission, and nothing else. In a simulation, `RoboticCell` derives from `RobotTeam` and adds the world, and `SimulatedMission` (in `Package`) derives from `Mission` and adds the faults, the story of the people, the perception mocks and the scenario logic. The decision code is the same object in both cases.

## 📚 Which library does a program link?

A program links one library; the libraries below it come with it.

| If the program must… | Link | Example |
|----------------------|------|---------|
| send commands and read measurements | `librobotik-runtime` | a motor test bench; the program of `make rt-witness` |
| also decide what to do next | `librobotik-autonomy` (and runtime) | a mission on real robots: [Run a mission without the simulator](../guides/run-a-mission-without-the-simulator.md) |
| test a job in a simulated world | `librobotik-simulation` (and the two others) | `robotik-sim`, `robotik-run`, the plugins, the tests |
| show a simulation in 3D | `librobotik-viewer` (over simulation): `RenderedScene`, drawn by the Compages renderer with OpenGL; the window `Viewer`; `OffscreenGpu`; `Mosaic` (several copies side by side) | `robotik-sim`, `robotik-example-view`, the offscreen test `tests/Viewer` |
| call RobotIK from another language | `librobotik-c` (C interface [robotik_c.h](../../bindings/c/robotik_c.h), over simulation) | PyRobotIK (`ctypes`), and later Rust, Julia or C# |

A program without a window can still need the simulation library. `robotik-run` has no window, but it needs the simulated world to check that the cube is in the box. A `StandaloneRobot` with a 3D scene needs it too, because the scene is in `Sim`.

Only `librobotik-viewer` draws. The simulation library builds the 3D world as entities, and publishes a feed of it (`SceneFeed`: the world, the time of each step, the cameras that wait for pictures). It never knows if a view watches. `RenderedScene` of `librobotik-viewer` draws what the world holds (the visuals of the robot links, kept as data by the Compages URDF loader, the shapes of the objects, the models of the people), adds the light and the floor, and gives the robot cameras their pictures. The world is the same without it ([RenderedScene.hpp](../../include/RobotIK/Viewer/RenderedScene.hpp)). The other libraries, and `librobotik-c`, never link it (`librobotik-viewer-c` gives the view to C and Python on top of it), so a training server or a robot carries no OpenGL. The program makes a view on the world of the simulation and attaches it to the feed, before the first step or later ([Show a simulation in a window](../guides/show-a-simulation-in-a-window.md)).

`librobotik-runtime` has no physics engine, no 3D world and no YAML reader. `librobotik-autonomy` adds the decisions, but still no world. On a robot, these are not in the control loop, and a small computer may not have the memory for them.

## ✅ The build checks the floors

A rule that only lives in a document is soon broken. Three checks keep the floors honest.

`make check-layers` ([check_layers.py](../../tests/scripts/check_layers.py)) compiles every file alone. It gives the compiler only the files of the layers that the file may use. An include of a higher layer is then "file not found", however the line is written. `Viewer` is the highest layer: no other layer sees it. `Autonomy` is compiled without `Simulation/` and without `Robot/RobotRuntime.hpp`: a skill cannot call the truth (`RoboticCell::requirePose`) nor reach the backend (`RobotRuntime::getBackend`), because these classes do not exist for it.

The libraries are linked with `--no-undefined` ([libraries.mk](../../src/libraries.mk)). If `librobotik-autonomy` calls a function that only the simulation defines, the link fails, even when the header was found.

`librobotik-runtime` must also compile without C++ exceptions (`-fno-exceptions`), the usual setting of a hard real-time program. `make check-no-exceptions` compiles each of its source files and public headers that way ([Errors without exceptions](14-the-real-time-core.md#-errors-without-exceptions)). The two other libraries keep their exceptions.

`make rt-witness` ([check_rt_witness.py](../../tests/scripts/check_rt_witness.py)) builds a small motor program with the include folders of the runtime only, links it with `librobotik-runtime` alone and runs it. A second program links a mission with `librobotik-autonomy` and `librobotik-runtime`, and runs a skill on a robot without physics. Neither loads MuJoCo. The script also refuses an OpenGL library, or a symbol of the Compages renderer, in the runtime, autonomy and simulation libraries and in `librobotik-c`. [Documentation tools](../tools/README.md#-check-the-build) explains the scripts.

## 🤝 Three habits in every layer

Each header starts with a contract (`@par Contract`): what the class promises, what it expects from the caller, and how it reports an error. A reader knows the rules of a class before reading its methods.

An error that comes from a file or from a user is a `Result`: a value that says "done" or "failed, because…". A mistake in the code, such as a joint name written in C++ that does not exist, throws an exception. The name of the method says it: a method that can throw for a wrong name starts with `require` (`requireRevolute("j")`).

An event is a `Signal` that the listeners subscribe to: `SkillScheduler::changed`, `Camera::frames`, `Simulation::ended`. Nobody asks again and again "did it change?".

## 🚧 Limits

The build still prepares MuJoCo and Pinocchio together (one third-party target), even when the program loads only Pinocchio. A computer without MuJoCo cannot yet build `librobotik-runtime`.

`librobotik-autonomy` links the network part of SFML, because BlackThorn uses it to send trees to its viewer. A robot program carries it without using it.

`Package` holds two different jobs: reading the files and loading the plugins. It could become two layers later (`Scenario` and `App`) without a change below it.

## 🔗 Next

[One step of a run](03-one-step.md): when each part runs, in which order.
