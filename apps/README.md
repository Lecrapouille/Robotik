# 🚀 The programs

[⏫ Project README](../README.md)

Three programs come with RobotIK. They hold no robot logic: they read a command line, open what the libraries give, and show or print the result. The same scenario gives the same run in each of them.

![UML package diagram of apps: sim uses robotik-viewer and host; run uses host and the extensions; host and gen use robotik-simulation.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../doc/README.md#-read-the-diagrams).

## 📄 Folders

| Folder | Program | What it is for |
|--------|---------|----------------|
| [sim/](sim/README.md) | `robotik-sim` | the window: 3D scene, panels, run bar; also the page of the web version |
| `run/` | `robotik-run` | the command line: a scenario, an experiment or a factory, then an exit code for the CI |
| `gen/` | `robotik-gen` | writes a robot of a world file as C++, during the build of a robot program |
| `host/` | `robotik-host` (library) | what `sim` and `run` share: the headless run ([Headless.hpp](host/Headless.hpp)) and the socket of another simulator ([ExternalServer.hpp](host/ExternalServer.hpp)) |

## 🧪 Try

```bash
./build/linux-gcc-debug/bin/robotik-run \
    build/linux-gcc-debug/lib/robotik/plugins/HelloWorld/scenarios/hello.scenario.yaml
```

The exit code is 0 when the run passed, 2 when it failed and 1 when a file did not load.

## 🧭 Rules

- A program never includes a private header of `src/`.
- `sim` and `run` register the [extensions](../extensions/README.md) in their `main`. A plugin never does.
- The loop of a run is in the library (`playRun`), not here: PyRobotIK calls it too.

## 🔗 See also

- [Hosts and plugins](../doc/architecture/12-hosts-and-plugins.md)
- [Getting started](../doc/tutorials/01-getting-started.md)
- [Compile a robot into its program](../doc/guides/compile-a-robot.md): what `robotik-gen` writes
