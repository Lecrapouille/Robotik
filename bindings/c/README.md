# 🔗 The C interface

[⏫ Project README](../../README.md)

Python, Rust or Julia cannot call C++ classes. They can all call C functions. This folder gives RobotIK as C functions, numbers and texts, so that one library serves every language. [PyRobotIK](https://github.com/Lecrapouille/PyRobotIK) loads it with `ctypes`.

![UML class diagram of bindings/c: PyRobotIK calls robotik_c.h and robotik_viewer_c.h; robotik_c.h drives StandaloneRobot, StandaloneSimulation and EnvironmentPool; robotik_viewer_c.h makes the views.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | Library | What it gives |
|------|---------|---------------|
| [robotik_c.h](robotik_c.h) | `robotik-c` | `rk_robot_*`: one robot; `rk_simulation_*` and `rk_run`: a scenario; `rk_pool_*`: many copies that learn |
| [robotik_viewer_c.h](robotik_viewer_c.h) | `robotik-viewer-c` | `rkv_*`: a window, or pictures without a screen |

They are two libraries because only the second one links OpenGL.

## 🔨 Build it

```bash
make robotik-c robotik-viewer-c
```

## 🧭 Rules

- No C++ exception leaves a function. A failure is `RK_ERROR` or `NULL`, and `rk_last_error()` gives the message.
- A change of a function raises `RK_API_VERSION`. PyRobotIK refuses another version instead of crashing.
- A new function has a test in `tests/CApi/`.

## 🔗 See also

- [Show a simulation in a window](../../doc/guides/show-a-simulation-in-a-window.md): the view from C
- [The layers](../../doc/architecture/02-the-layers.md): which library to link
