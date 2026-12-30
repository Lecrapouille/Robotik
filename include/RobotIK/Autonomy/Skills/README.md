# 📁 Autonomy/Skills

[⏫ Autonomy](../README.md)

A behavior tree or a planner answers "what should be done". The skill scheduler answers "what can be done now". A skill is one action of a robot (move the arm, grasp a cube). It is ticked again and again until it succeeds or fails. Its `SkillSpec` lists the resources it reserves, its priority and its preconditions. Before a skill starts, the scheduler checks that its resources are free and its preconditions true; it can also make it wait, preempt it, cancel it, or stop it when a resource fails.

![UML class diagram of Autonomy/Skills: SkillNodes requests skills from the SkillScheduler; the scheduler owns Skill objects and one SkillRun per request and knows the ResourceManager; each skill has a SkillSpec; Skill and CellSkill derive from SkillBase, the motion skills and your skills from Skill.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [Skill.hpp](Skill.hpp) | the base class of a skill (`tick`, `cancel`, `stopping`, `reset`) and its `SkillSpec` |
| [CellSkill.hpp](CellSkill.hpp) | a skill that drives no robot (a belt, a light): it reads the `CellContext` |
| [SkillScheduler.hpp](SkillScheduler.hpp) | admits, ticks, preempts and stops the requested skills; `changed` signal |
| [SkillNodes.hpp](SkillNodes.hpp) | the behavior tree nodes that request skills; the only header that includes BlackThorn |
| [MotionSkills.hpp](MotionSkills.hpp) | ready-made skills: `HomeSkill`, `MoveJointsSkill`, `MoveJointSkill`, `MoveTCPSkill`, `MoveLinearSkill`, `StopSkill` |
| [ObjectSkills.hpp](ObjectSkills.hpp) | skills on objects: `DetectSkill`, `AboveSkill`, `GraspSkill`, `ReleaseSkill`, and `addGripperSkills` for an arm with a vacuum cup |

## 🧩 One skill for every object

`skills.add({ .name = "Grasp(?object)" }, maker)` registers one skill for all the objects of the world. The scheduler makes `Grasp(red_cube)` when a tree, a plan or a program asks for it (`obtain`).

## 🔁 The states of a request

`request` gives a `RunId` and the run is waiting. It runs when its resources are free and its preconditions true, then ends succeeded or failed. A cancel or a preemption makes it stop: it keeps its resources until `stopping()` says the robot is safe. A lost resource ends it failed at once. Because the scheduler gives a skill all its resources at once or none, two skills never block each other on resources.

## 🔗 See also

- [Skills and behavior trees](../../../../doc/concepts/07-skills-and-behavior-trees.md)
- [Skill runs](../../../../doc/architecture/09-skill-runs.md)
- [Behavior tree file](../../../../doc/reference/05-behavior-tree-file.md)
