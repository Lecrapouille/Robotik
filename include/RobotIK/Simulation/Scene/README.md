# 📁 Simulation/Scene

[⏫ Simulation](../README.md)

A robot on hardware has no 3D world, and librobotik-runtime must not need Compages. So the robot does not know how it is drawn: a `RobotScene` reads its runtime after each step and moves the entities of its links in the Compages world. A `SceneFeed` tells a view what to follow (the world, each step, the cameras that wait for pictures, the end) without the simulation ever calling a view.

![UML class diagram of Simulation/Scene: StandaloneRobot owns a RobotRuntime, a RobotScene and a SceneFeed; RobotScene reads the RobotRuntime and writes the Compages world; a RenderedScene attaches to the SceneFeed.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [RobotScene.hpp](RobotScene.hpp) | one robot in the Compages world: links follow the joints and the true base |
| [SceneFeed.hpp](SceneFeed.hpp) | what a view follows: world, framing, time, signals `stepped`, `rendering`, `closing`, fed cameras |
| [StandaloneRobot.hpp](StandaloneRobot.hpp) | opens one robot ready to move, without a cell nor a physics engine |
| [Components/](Components/README.md) | the ECS components: labels of robots, look and truth of objects and people |

## 🧭 Rules

A view attaches with `RenderedScene::attach(feed)` before the first step or in the middle of a run, and detaches at any time. A view outlives the simulation: it detaches on `closing`.

## 🔗 See also

- [Simulated and real sensors](../../../../doc/concepts/12-simulated-and-real-sensors.md)
- [Viewer/](../../Viewer/README.md)
