# 🧠 autonomy

[⏫ The four libraries](../README.md)

The code that decides must be the same in the simulator and on the real robot. So `librobotik-autonomy` does not see the simulator: it reads beliefs, chooses what to do and commands a robot, without a way to look at the truth.

![UML package diagram of src/autonomy: Mission uses Dialog, Planning and Grafcet; Planning runs Skills and asks Kairos through PlanningEngine; Beliefs take the detections of Perception.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../doc/README.md#-read-the-diagrams).

## 📄 Folders

| Folder | Public headers | What the code here adds |
|--------|----------------|-------------------------|
| `Mission/` | [Mission](../../include/RobotIK/Mission/README.md) | which goal (`Supervisor`), how to reach it (`MethodRunner`), which question to ask (`Inquiry`), what is wrong before the start (`RoleCheck`) |
| `Planning/` | [Planning](../../include/RobotIK/Autonomy/Planning/README.md) | the interface of a planner (`PlanningEngine`), the order of the steps (`PlanGraph`), a plan as a tree (`TreeText`) |
| `Planning/Kairos/` | none | the only file that includes Kairos |
| `Dialog/` | [Dialog](../../include/RobotIK/Autonomy/Dialog/README.md) | from what a person says to a goal |
| `Skills/` | [Skills](../../include/RobotIK/Autonomy/Skills/README.md) | which skill runs, on which device; the tree nodes of BlackThorn |
| `Perception/` | [Perception](../../include/RobotIK/Autonomy/Perception/README.md) | from a picture to a detection, and to a person that is followed |
| `Grafcet/` | [Grafcet](../../include/RobotIK/Autonomy/Grafcet/README.md) | a GRAFCET as the controller |
| this folder | [Autonomy](../../include/RobotIK/Autonomy/README.md) | what the robot believes (`Beliefs.cpp`), and the questions on it (`BeliefQueries.hpp`) |

## 🧭 Rules

- No include of `simulation/`, and none of `RobotRuntime.hpp` outside `Mission/`: the compiler refuses it (`make check-layers`).
- A predicate has one value, computed by `Knowledge`. The planner, the role and the dialog read it there.

## 🔗 See also

- [How a mission decides](../../doc/architecture/16-how-a-mission-decides.md)
- [What a skill sees](../../doc/architecture/06-what-a-skill-sees.md)
- [extensions/](../../extensions/README.md): the language models and the rules in Prolog
