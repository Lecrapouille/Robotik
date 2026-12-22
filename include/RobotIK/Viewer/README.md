# 📁 Viewer

[⏫ RobotIK public headers](../README.md)

The simulation library never draws, so it runs on a server without a screen. A program that wants to see the simulation makes a view and attaches it to the feed of the simulation. Viewer is the only layer with OpenGL: no other layer and no C interface below `robotik-viewer-c` includes or links it. A step uses no GPU, except for the pictures of the robot cameras when the scenario asks for them.

![UML class diagram of Viewer: Viewer owns a Mosaic, which owns RenderedScene objects; a RenderedScene attaches to a SceneFeed, owns RenderedCamera objects and uses the Compages renderer; RenderedCamera implements FrameSource; OffscreenGpu stands alone.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [RenderedScene.hpp](RenderedScene.hpp) | a Compages scene on a world: light, floor, view camera, meshes, people; `attach`, `render`, `takePicture` |
| [RenderedCamera.hpp](RenderedCamera.hpp) | the pictures of one robot camera, drawn from its place |
| [Mosaic.hpp](Mosaic.hpp) | one `RenderedScene` per tile: copies of a scenario side by side |
| [Viewer.hpp](Viewer.hpp) | a GLFW window with an orbit camera, no panels, for a program of a few lines |
| [OffscreenGpu.hpp](OffscreenGpu.hpp) | an OpenGL context without a window (EGL), for tests, reports and videos |

## 🧭 Rules

A view never changes a run. `perception.fidelity` decides whether cameras are drawn: with `sensed` the feed lists them; with `truth` or `noisy_truth` they are never drawn. A host attaches its view after the open, then calls `SimulatedMission::checkPictures()`.

## 🔗 See also

- [Simulated and real sensors](../../../doc/concepts/12-simulated-and-real-sensors.md)
- [Getting started](../../../doc/tutorials/01-getting-started.md)
- [Scene/](../Simulation/Scene/README.md)
