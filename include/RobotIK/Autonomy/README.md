# 📁 Autonomy

[⏫ RobotIK public headers](../README.md)

Autonomy is the code that decides what the robot does: the skills, the beliefs, the planner, the GRAFCET, the perception and the dialog. It sits beside the simulation, never above it. The compiler builds it without `Simulation/` and without `Robot/RobotRuntime.hpp`, so a skill cannot read the ground truth nor reach the simulator. What decides sees a context (`CellContext`, `RobotContext`) with the beliefs, the time and the robots, and nothing else.

![UML package diagram of Autonomy: Dialog uses Skills and Planning, Planning and Grafcet use Skills, Skills use Context, Perception uses Beliefs, Context uses Beliefs and the Robot layer.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [Context.hpp](Context.hpp) | `CellContext` (beliefs, time, every robot, devices) and `RobotContext` (one robot more) |
| [Beliefs.hpp](Beliefs.hpp) | what the robot believes about objects and people: poses, sizes, age of each observation |
| [Skills/](Skills/README.md) | skills, the skill scheduler and the behavior tree nodes |
| [Planning/](Planning/README.md) | the PDDL planner and the executor of its plans |
| [Grafcet/](Grafcet/README.md) | a GRAFCET (IEC 60848) that drives the skills in place of a tree |
| [Perception/](Perception/README.md) | camera detectors, the person tracker, localization from markers |
| [Dialog/](Dialog/README.md) | a person talks, a language model fills the arguments of a tool |
| [Agents/](Agents/README.md) | a policy that reads a list of numbers and gives a list of numbers |

## 🧭 Rules

A skill sees only `RobotContext`: the API of its robot and the beliefs. Truth queries (`RoboticCell::requirePose`) are for metrics, assertions and rewards. When a scenario feeds the beliefs from the truth (`perception.fidelity: truth`), the simulated mission does it and writes it in the run report; a skill never does.

Only `Skills/SkillNodes.hpp` includes BlackThorn, and only the private `src/RobotIK/Autonomy/Planning/Kairos/` includes Kairos.

## 🔗 See also

- [Skills and behavior trees](../../../doc/concepts/07-skills-and-behavior-trees.md)
- [Truth and belief](../../../doc/architecture/10-truth-and-belief.md)
- [What a skill sees](../../../doc/architecture/06-what-a-skill-sees.md)
