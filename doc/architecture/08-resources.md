# 🔒 Resources

[⏫ Architecture](README.md)

In a kitchen with one oven, two cooks must not use it at the same time with two different temperatures. A robot has the same problem. Several parts of a program want to move it: a behavior tree, a plan, a button of the simulator, the scenario logic, later an AI. Two of them must never drive the same arm at once. RobotIK solves this with resources and a referee, the scheduler.

This page explains how it works inside. How to declare the resources of a skill is in [Skills, the scheduler and behavior trees](../concepts/04-skills-and-behavior-trees.md).

## 🔩 A resource and its lease

A resource is a part that two skills must not use at once in conflicting ways. Each actuator and each sensor is a resource, named after its robot: `left.arm`, `left.gripper`, `right.wrist_camera`. A scenario logic can add more, for example a zone of the table. A file may write the short name (`arm`) when only one robot has this device. In C++, a skill reserves the resource of the device it found: `actuators.getResource(*group)`.

The `ResourceManager` keeps the resources in arrays indexed by a `ResourceId`. For each one it knows a name, a health (failed or not), one exclusive owner and a count of shared users. With several robots, one manager holds the resources of the whole world.

A `ResourceLease` is the right to use a set of resources, like a key that opens several doors. `acquire` gives all of them or none, so a skill never holds half of what it needs. Before it gives them, the manager sorts the list and merges the duplicates: a resource asked twice is held once, and exclusive access wins over shared access. An unknown id is a conflict, never a write outside the arrays. The lease gives the resources back when it is released or destroyed.

## ⚖ Two guards: who may act, who may write

The `SkillScheduler` decides who has the right to act. At each step it stops the runs that lost a resource, admits the waiting requests by priority, and runs the admitted skills. It only answers and records. It never chooses what to do next: that is the job of the tree or the plan.

The actuators refuse a command without that right. While the scheduler runs a skill, it opens a `WriterScope` with the id of the skill. A `JointGroup` or a `Motor` guards its joints with its resource, and a `VacuumGripper` guards its pump. Before each command (`moveTo`, `spin`, `push`, `release`, `suction`), `ResourceManager::checkWrite` compares the owner of the resource with the current writer. When another owner holds the resource, the command throws `std::logic_error`.

An exception is the right answer here, and not a `Result`. A command that goes around the scheduler is a mistake in the code, like an unknown joint name written in C++. Before this check, the leases were only advice: the scenario logic writes after the scheduler in a step, so its command replaced the command of the skill without any message.

## 🚪 Writes that are not checked

Some writes are free on purpose:

- A free resource stays writable. `WaveLogic` commands its joint from `act` and needs no lease, because no skill holds the arm.
- A scenario logic that wants to keep the joints for a while takes a lease itself (`resources.acquire`, owner `ANONYMOUS`). The skills that need them then wait with the reason `Busy`.
- The safe state of a failed actuator is written by the robot under the writer `SAFETY`, whoever holds the actuator.
- The measures (`measureJoint`, `measureHolding`) and the reset are written by the `RobotRuntime`. They are not commands.

The check costs one compare of two integers when the resource is free, and reads no name. A joint keeps the first resource that guards it: one actuator per joint.

## 🔍 Who answers what

Resources, beliefs and preconditions answer different questions. A decision that comes from an AI can be wrong, so each question must have one place:

| Question about a camera and a cube | Answered by |
|------------------------------------|-------------|
| Does the camera work? Who uses it? | `ResourceManager` |
| Does the robot believe it saw the cube? | `Beliefs` |
| Is the cube really there? | the ground truth (assertions only) |
| May the robot grasp the cube now? | a precondition of the skill |
| Must the cube be in the box? | the goal of the planner |

## 🚧 Limits

- No composite resources yet: a group such as `upper_body`, made of two arms and a torso, is planned (see `ROADMAP.md`).
- No mix of commands: two skills cannot share a joint, even with compatible commands.
- The write check runs when the program runs, not when it compiles. A lease that gives a writable view of its joints would let the compiler refuse the mistake. It is planned if the check at run time is not enough.

## 🔗 Next

[The life of a skill run](09-skill-runs.md): what happens to a request from the queue to its end.
