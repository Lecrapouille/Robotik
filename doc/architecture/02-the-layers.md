# 🧅 The layers

[⏫ Architecture](README.md)

Think of a building. The ground floor holds the floors above it, but it does not depend on them: you can live on the ground floor while the top floor is not built. RobotIK is cut in the same way. Each layer uses only the layers below it. So a project takes the smallest part it needs: a script that moves one arm does not load the planner, and a test of a skill does not open a window. [Four programs, one per layer](../tutorials/02-three-programs.md) shows a program for each floor.

![The layers from the top: Package, then Cell and Mission side by side, Sim under Cell and Autonomy under Mission, then Backends and Robot side by side, Hal and Common; each layer names its library.](images/layers.svg)

## 🏢 The floors, from the bottom

| Layer | In everyday words | Main classes |
|-------|-------------------|--------------|
| `Common` | Tools for everyone: units, positions, errors, random numbers | `Pose`, `Result`, `Seed` |
| `Hal` | The plug that a simulator or a real robot must fit (hardware abstraction layer) | `RobotBackend`, `PhysicsWorld`, `Clock` |
| `Robot` | The robots: joints, sensors, tools, and the robots that run together | `Robot`, `RobotRuntime`, `RobotTeam` |
| `Backends` | The things that fit the plug: MuJoCo or another simulator | `MujocoBackend`, `ExternalWorld` |
| `Sim` | One simulated robot and its files: the robot drawn in the 3D world, asset packs, YAML trees | `RobotScene`, `StandaloneRobot`, `AssetResolver`, `ConfigNode` |
| `Cell` | The world: several robots, objects, and what is really true | `RoboticCell` |
| `Autonomy` | What decides: skills, beliefs, plans | `Skill`, `SkillScheduler`, `Beliefs` |
| `Mission` | A job: a team of robots and its autonomy put together, step by step, on real robots or simulated | `Mission`, `MissionDialog` |
| `Package` | The simulation of a job, the files and the plugins: the story, the faults, worlds, scenarios, verdicts | `SimulatedMission`, `Simulation`, `PluginSession` |

`Robot` and `Backends` are side by side too: a robot does not know which simulator or driver moves it.

`Cell` and `Autonomy` are on the same floor, side by side, and they do not see each other. This is on purpose. `Cell` knows the truth: where the cube really is. `Autonomy` decides, and a real robot never knows the truth. It only knows what its sensors told it. If a skill could read the truth, it would work in simulation and fail on the real robot. [What a skill sees](06-what-a-skill-sees.md) explains this choice.

## 📚 Three libraries

The public headers and sources of the simulation share the `Simulation/` folder. The compiler still checks each [layer inside it](14-source-layout.md) separately.

The floors are built into three shared libraries. A program links only the one it needs, and the libraries below it come with it.

| Library | Floors | Needs | Who links it |
|---------|--------|-------|--------------|
| `librobotik-rt` | `Common`, `Hal`, `Robot` | Pinocchio (kinematics), Ruckig (motion), the maths of Compages | a program that drives motors on a robot |
| `librobotik-core` | `Autonomy`, `Mission` | `librobotik-rt`, BlackThorn (trees), Kairos (planner), timed Petri nets | a program that also decides: a mission on real robots |
| `librobotik-simulation` | `Backends`, `Sim`, `Cell`, `Package` | `librobotik-core`, MuJoCo, the 3D world of Compages, YAML | the hosts, the plugins, the tests |

The real-time library has no physics engine, no 3D world and no YAML reader: on a robot, these are not in the control loop. `make rt-witness` compiles a small motor program with the include folders of `librobotik-rt` only, links it with this library alone, and runs it. Each library is linked with `--no-undefined`: a call to a library above it is an error at the link.

`Mission` is in `librobotik-core`: it runs on a `RobotTeam` and reads no truth, so a program on a real robot builds one on its team without the simulation. `SimulatedMission`, in `Package`, derives from it and adds the cell (physics, truth), the story of the people, the faults and the scenario logic. `make rt-witness` also links a mission with `librobotik-core` and `librobotik-rt` alone, and runs a skill on a robot without physics.

## ✅ The compiler checks the floors

A rule that only lives in a document is soon broken. `make check-layers` (`tests/scripts/check_layers.py`) compiles every file alone. It gives the compiler only the folders of the layers that the file may use. An include of a higher layer is then "file not found", however the line is written.

`Autonomy` is compiled without `Simulation/` and `Robot/RobotRuntime.hpp`. A skill or the planner cannot call the truth (`RoboticCell::requirePose`) nor reach the simulator (`RobotRuntime::getBackend`): the classes do not exist for it. `Mission` is compiled without `Simulation/`: the job of the robots cannot read the truth either.

## 🤝 How the parts talk

Three habits are the same in every layer:

- Each header starts with a contract (`@par Contract`): what the class promises, what it expects from the caller, and how it reports an error.
- An error that comes from a file or a user is a `Result`, a value that says "done" or "failed, because...". A mistake in the code (a joint name that does not exist, written in C++) throws an exception.
- An event is a `Signal` that the listeners subscribe to: `SkillScheduler::changed`, `Camera::frames`, `Simulation::ended`. Nobody asks again and again "did it change?".

## 🚧 Limits

`Package` holds two different jobs: reading the files and loading the plugins. It could become two layers later (`Scenario` and `App`) without a change below it.
