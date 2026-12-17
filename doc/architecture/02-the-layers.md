# 🧅 The layers

[⏫ Architecture](README.md)

Think of a building. The ground floor holds the floors above it, but it does not depend on them: you can live on the ground floor while the top floor is not built. RobotIK is cut in the same way. Each layer uses only the layers below it. So a project takes the smallest part it needs: a script that moves one arm does not load the planner, and a test of a skill does not open a window. [Four programs, one per layer](../tutorials/02-three-programs.md) shows a program for each floor.

![The layers from the top: Package, Mission, then Cell and Autonomy side by side, then Robot, Backends, Hal and Common, with their main classes.](images/layers.svg)

## 🏢 The floors, from the bottom

| Layer | In everyday words | Main classes |
|-------|-------------------|--------------|
| `Common` | Tools for everyone: units, positions, errors, random numbers | `Pose`, `Result`, `Seed` |
| `Hal` | The plug that a simulator or a real robot must fit (hardware abstraction layer) | `RobotBackend`, `PhysicsWorld`, `Clock` |
| `Backends` | The things that fit the plug: MuJoCo, another simulator, later the motor drivers | `MujocoBackend`, `ExternalWorld` |
| `Robot` | One robot: its joints, sensors, tools | `Robot`, `RobotRuntime` |
| `Cell` | The world: several robots, objects, and what is really true | `RobotTeam`, `RoboticCell` |
| `Autonomy` | What decides: skills, beliefs, plans | `Skill`, `SkillScheduler`, `Beliefs` |
| `Mission` | A job: a cell and its autonomy put together, step by step | `Mission` |
| `Package` | The files and the plugins: worlds, scenarios, verdicts | `Simulation`, `PluginSession` |

`Cell` and `Autonomy` are on the same floor, side by side, and they do not see each other. This is on purpose. `Cell` knows the truth: where the cube really is. `Autonomy` decides, and a real robot never knows the truth. It only knows what its sensors told it. If a skill could read the truth, it would work in simulation and fail on the real robot. [What a skill sees](06-what-a-skill-sees.md) explains this choice.

## ✅ The compiler checks the floors

A rule that only lives in a document is soon broken. `make check-layers` (`tests/scripts/check_layers.py`) compiles every file alone. It gives the compiler only the folders of the layers that the file may use. An include of a higher layer is then "file not found", however the line is written.

`Autonomy` is compiled without `Cell/`, `Backends/` and `Robot/RobotRuntime.hpp`. A skill or the planner cannot call the truth (`RoboticCell::requirePose`) nor reach the simulator (`RobotRuntime::getBackend`): the classes do not exist for it.

## 🤝 How the parts talk

Three habits are the same in every layer:

- Each header starts with a contract (`@par Contract`): what the class promises, what it expects from the caller, and how it reports an error.
- An error that comes from a file or a user is a `Result`, a value that says "done" or "failed, because...". A mistake in the code (a joint name that does not exist, written in C++) throws an exception.
- An event is a `Signal` that the listeners subscribe to: `SkillScheduler::changed`, `Camera::frames`, `Simulation::ended`. Nobody asks again and again "did it change?".

## 🚧 Limits

`Package` holds two different jobs: reading the files and loading the plugins. It could become two layers later (`Scenario` and `App`) without a change below it.
