# 📁 Mission

[⏫ RobotIK public headers](../README.md)

The team is what moves (`RoboticCell`: robots, devices, clock); the mission is what the robots do. A `Mission` chooses the skills, shares the devices, updates the beliefs and talks with the people. It works on a `RoboticCell&` and sees Robot and Autonomy, never the simulation. So the same mission runs on real robots. In the simulator, `SimulatedMission` (Simulation/Package) derives from it and adds the cell, the story, the faults and the scenario logic through its hooks.

![UML class diagram of Mission: Mission works on a RoboticCell, owns its MissionSpec, the Beliefs, the SkillScheduler, an optional Knowledge, a MethodRunner, an optional Supervisor with its Agenda and an optional MissionDialog; the MethodRunner owns one of a behavior tree, a PlanExecutor and a GrafcetController; SimulatedMission derives from Mission.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [Mission.hpp](Mission.hpp) | the step loop, `start()`, `submit` and `cancel` for the goals, `evaluate` and `learn` for the facts, `diagnostics` for an interface, and the hooks |
| [MissionSpec.hpp](MissionSpec.hpp) | plain data: what the robot knows (domain, facts, rules), its role, how it searches, a tree or a GRAFCET, perception, trajectories, dialog |
| [Agenda.hpp](Agenda.hpp) | the goals, their order and their state; `Attempt`: how each one was tried |
| [MissionDialog.hpp](MissionDialog.hpp) | microphone to conversation to speaker; a complete request starts a skill or a goal |

## 🔁 One step

`Mission::step(dt)` steps the team, updates the perception and the beliefs, runs the controller (a behavior tree, a GRAFCET, or the goals of the agenda), then the skill scheduler. A simulation overrides the hooks (`beforeDecide`, `afterStep`...) to add what only it has. The clock is the one of the team: no decision reads `std::chrono`.

## 🧩 Who does what

`Mission` holds the parts and gives the order of a step. The work is in classes of `src/autonomy/Mission/`, private to the library:

| Class | Its question |
|-------|--------------|
| `MethodRunner` | How to run a method? It makes a tree, a plan or a GRAFCET, runs one at a time, pauses it, and stops it with its skills |
| `Supervisor` | Which goal, and which method? It reads the `Agenda` and gives the methods to the `MethodRunner`. It exists when the mission has goals to reach |
| `Inquiry` | No plan: is there a question whose answer would help? It supposes the answers and plans again |
| `RoleCheck` | Does the role fit the domain and the skills? Before the run |
| `CameraFeed` | What did the cameras see? It gives the pictures of a step to the detectors, once the robots moved |
| `MissionQueries` | What may an assertion ask? `(believed ...)`, `(skill_succeeded ...)`, `(input ...)` |

A pause belongs to the `MethodRunner` alone. The supervisor asks nothing new during a pause, and the goal goes on after it.

## 🔗 See also

- [How a mission decides](../../../doc/architecture/16-how-a-mission-decides.md): from a sentence to a motion
- [One step](../../../doc/architecture/03-one-step.md)
- [Four small programs](../../../doc/tutorials/02-four-small-programs.md)
- [Who owns state](../../../doc/architecture/11-who-owns-state.md)
