# 📁 Autonomy/Planning

[⏫ Autonomy](../README.md)

A planner finds the order of actions that reaches a goal, such as `(in red_cube box)`. The PDDL domain file is the only place where actions and their effects are written. The scenario logic links names: each predicate to an observer that reads the beliefs, each action to a skill. `Knowledge` says which facts are true now. The `PlanExecutor` builds the problem from them, asks the planner for a plan, turns each step into a subtree that requests a skill, and checks each effect in the beliefs. If the world does not match, it plans again.

Steps that do not depend on each other run together (`planner.parallel`). The order comes from what each action reads and changes and from the resources of its skills, never from C++.

![UML class diagram of Autonomy/Planning: Knowledge reads a KnowledgeSpec, the observers of the PlanningDomain and an optional InferenceEngine; the PlanExecutor asks Knowledge for the true facts, owns its PlannerSpec and the private PlanningEngine built on Kairos, takes a Goal and requests skills from the SkillScheduler; the PlanningDomain observers read the Beliefs.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [PlanExecutor.hpp](PlanExecutor.hpp) | plans, runs the steps as skills, checks the effects, plans again |
| [PlanningDomain.hpp](PlanningDomain.hpp) | binds predicates to observers on the beliefs or to rules in C++, and actions to skills |
| [Knowledge.hpp](Knowledge.hpp) | whether a fact is true for the robot now, rules included; the planner, the recipes and `keep` ask it |
| [InferenceEngine.hpp](InferenceEngine.hpp) | what reads a file of rules (Prolog is in `src/prolog/`) |
| [Observers.hpp](Observers.hpp) | the usual observers: what is held, an empty hand, an object in a place, an object seen |
| [PlannerSpec.hpp](PlannerSpec.hpp) | plain data: `KnowledgeSpec` (domain, facts, rules) and `PlannerSpec` (how it searches) |
| [Pddl.hpp](Pddl.hpp) | a `Goal`; reads the PDDL domain: types, predicates, actions, literals |
| [PlanTypes.hpp](PlanTypes.hpp) | what the planner gives back: result of a search, order of the steps, PA-BT tree |

## 🧭 Rules

An observer reads the beliefs, never the truth. A rule keeps what is unknown: it never answers false for it. An effect is done only when the beliefs show it (`verify: observed`: seen after the start of the step). The search engine and the plan graph are private to the core (`src/RobotIK/Autonomy/Planning/`).

## 🔗 See also

- [PDDL planner](../../../../doc/concepts/08-pddl-planner.md)
- [PDDL planner reference](../../../../doc/reference/06-pddl-planner.md)
