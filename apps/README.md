# 🚀 The programs

[⏫ Project README](../README.md)

RobotIK is a set of libraries. This folder has the programs that come with them. You need none of them to write your own program: see the [C++ examples](../doc/examples/README.md).

## 🧭 Choose a program

| You want to | Program | Example |
|---|---|---|
| Watch a robot work, change a scenario, move the arm by hand | [`robotik-sim`](sim/README.md), a window | `robotik-sim pick.scenario.yaml` |
| Know if a scenario passes, in a script or a CI | `robotik-run`, a command line | `robotik-run pick.scenario.yaml` |
| Write `arm.shoulder()` in your C++ | `robotik-gen`, called by the build | `#include "generated/robots/Arm6.hpp"` |

`robotik-sim` and `robotik-run` read the same files and give the same run. Use the window to understand a failure, and the command line to check that it does not come back.

After `make`, the programs are in `build/linux-gcc-debug/bin`. The name of this folder changes with the system, the compiler and the mode. Run the commands below from the root of the repository.

## 🖥 `robotik-sim`: watch a run

```bash
build=build/linux-gcc-debug
hello="$build/lib/robotik/plugins/HelloWorld/scenarios/hello.scenario.yaml"
"$build/bin/robotik-sim" "$hello"
```

The window shows the 3D scene, and also what the robot believes, what it plans and why it waits. [Getting started](../doc/tutorials/01-getting-started.md) explains the panels. With `--headless`, the same program opens no window and does the work of `robotik-run`.

## ⌨ `robotik-run`: check a scenario

```bash
"$build/bin/robotik-run" "$hello"
echo $?
```

It prints one line per assertion, then the verdict. The exit code is for a script:

| Exit code | Meaning |
|---|---|
| 0 | The run passed. |
| 2 | The run ended and an assertion failed. |
| 1 | The run did not start: a file is missing or has a mistake. The message says which one. |

It also takes an experiment (many runs) and a factory (several cells). The options used most:

| Option | Use it to |
|---|---|
| `--seed 7` | play the run again with the same random numbers |
| `--trace` | print what happens during the run |
| `--report r.json` | keep the results for another program |
| `--real-time` | run at the speed of a clock, and not as fast as possible |
| `--jobs 4` | play four runs of an experiment together |

`robotik-run` without an argument prints all the options.

## 🏷 `robotik-gen`: give names to the parts of a robot

`robotik-gen` reads a world file and writes a C++ header: one class per robot, with one method per joint, device and link. The header also has the model of the robot, so a program on a real robot reads no YAML file.

The build calls it for you. Two lines in a `.mk` file are enough:

```makefile
app.GENERATED_HEADERS := generated/robots/Arm.hpp
$(eval $(call ROBOTIK_GENERATE,generated/robots/Arm.hpp,worlds/arm.world.yaml,arm))
```

The header goes in the folder of the build, here `build/linux-gcc-debug/gen/generated/robots/Arm.hpp`. The word `generated` in the `#include` says that nobody writes this file by hand: to change it, change the world file. To see what it contains, build [lesson 01](../doc/examples/01-InspectRobot.cpp) and open `generated/robots/Arm6.hpp`. To use it for your robot, read [Compile a robot](../doc/guides/compile-a-robot.md).

## 🔧 For the developers of RobotIK

These programs hold no robot logic. They read a command line, open what the libraries give, and show or print the result.

![UML package diagram of apps: sim uses robotik-viewer and host; run uses host and the extensions; host and gen use robotik-simulation.](architecture.svg)

The figure is drawn by [header_diagrams.py](../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../doc/README.md#-read-the-diagrams).

| Folder | What it holds |
|--------|---------------|
| [sim/](sim/README.md) | the window, its panels, and the page of the web version |
| `run/` | the `main` of the command line |
| `gen/` | the `main` of the generator, and [gen.mk](gen/gen.mk), the rules for your `.mk` files. The text itself is written by the library ([RobotSource.hpp](../include/RobotIK/Simulation/Cell/RobotSource.hpp)) |
| `host/` | `robotik-host`, a library shared by `sim` and `run`: the options and the printing ([Headless.hpp](host/Headless.hpp)), and the connection with another simulator ([ExternalServer.hpp](host/ExternalServer.hpp)) |

Three rules keep the programs small:

- A program never includes a private header of `src/`.
- `sim` and `run` register the [extensions](../extensions/README.md) in their `main`. A plugin never does.
- The loop of a run is in the library (`playRun`), not here: PyRobotIK calls it too.

## 🔗 See also

- [Hosts and plugins](../doc/architecture/12-hosts-and-plugins.md): how a program finds and opens a plugin
- [The scenario file](../doc/reference/04-scenario-file.md)
