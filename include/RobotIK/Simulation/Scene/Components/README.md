# 📁 Simulation/Scene/Components

[⏫ Simulation/Scene](../README.md)

The 3D world of the simulator is an ECS world (entity component system) of Compages: robots, cubes, cameras and people are entities, which are only numbers. Components are the plain structs attached to them. Some are labels that let a panel find the robots. Others are the truth and the look of the objects: what a view draws and what metrics read. Skills never read them; they read the beliefs.

![UML class diagram of Simulation/Scene/Components: an Entity holds components of Robots.hpp and Objects.hpp; SimulatedCell and RobotScene write them; RenderedScene and the metrics read Objects.hpp.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [Robots.hpp](Robots.hpp) | `RobotTag`, `RobotIdentity`, `TeachMarker`: labels to find robots and waypoints |
| [Objects.hpp](Objects.hpp) | `Shape`, `PhysicsBody`, `Decoration`, `ActorLook`, `ActorState`, `Speech`, `GroundPicture`, `Canvas` |

## 🧭 Rules

The look is data: the simulation writes a component, and a view, if any, draws it. A plugin does not own entities; it finds them by id each time.

## 🔗 See also

- [Truth and belief](../../../../../doc/architecture/10-truth-and-belief.md)
- [Who owns state](../../../../../doc/architecture/11-who-owns-state.md)
