# 🎥 viewer

[⏫ The four libraries](../README.md)

A training server has no screen, and a robot has no graphics card. So the drawing is apart: `librobotik-viewer` is the only library that links OpenGL. It looks at a simulation and never changes it: a run gives the same result with and without a view.

![UML class diagram of src/viewer: Viewer draws a Mosaic, a Mosaic owns RenderedScene objects, a RenderedScene reads a SceneFeed and draws with the Compages renderer, a RenderedCamera asks it for pictures.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it does |
|------|--------------|
| `RenderedScene.cpp` | draws what the world holds: robots, objects, people, light, floor, the path of a tool |
| `Mosaic.cpp` | several copies of a scenario side by side |
| `Viewer.cpp` | a window with a camera that the mouse turns |
| `OffscreenGpu.cpp` | OpenGL without a window (EGL, on Linux); `OffscreenGpuNone.cpp` refuses on the other systems |
| `RenderedCamera.cpp` | the pictures of a robot camera |
| `Pictures.hpp` | private: from the pixels of the graphics card to an `Image` |

The public headers are in [Viewer](../../include/RobotIK/Viewer/README.md).

## 🔗 See also

- [Show a simulation in a window](../../doc/guides/show-a-simulation-in-a-window.md)
- [Simulated and real sensors](../../doc/concepts/12-simulated-and-real-sensors.md)
- [apps/sim/](../../apps/sim/README.md): the simulator, which draws the same `RenderedScene` inside its panels
