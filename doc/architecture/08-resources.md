# 🔒 Resources

[⏫ Architecture](README.md)

In a kitchen with one oven, two cooks must not use it at the same time with two different temperatures. A robot has the same problem. Several parts of a program want to move it: a behavior tree, a plan, a button of the simulator, the scenario logic, later an AI. Two of them must never drive the same arm at once. RobotIK solves this with resources and a referee, the scheduler.

This page explains how it works inside. How to declare the resources of a skill is in [Skills, the scheduler and behavior trees](../concepts/07-skills-and-behavior-trees.md).

## 🔩 A resource and its lease

A resource is a part that two skills must not use at once in conflicting ways. Each actuator and each sensor is a resource, named after its robot: `left.arm`, `left.gripper`, `right.wrist_camera`. A scenario logic can add more, for example a zone of the table. A file may write the short name (`arm`) when only one robot has this device. In C++, a skill reserves the resource of the device it found: `actuators.resource(*group)`.

The `ResourceManager` keeps the resources in arrays indexed by a `ResourceId`. For each one it knows a name, a health (failed or not), one exclusive owner and a count of shared users. With several robots, one manager holds the resources of the whole world.

A `ResourceLease` is the right to use a set of resources, like a key that opens several doors. `acquire` gives all of them or none, so a skill never holds half of what it needs. Before it gives them, the manager sorts the list and merges the duplicates: a resource asked twice is held once, and exclusive access wins over shared access. An unknown id is a conflict, never a write outside the arrays. The lease gives the resources back when it is released or destroyed.

## ⚖ Two guards: who may act, who may write

The `SkillScheduler` decides who has the right to act. At each step it stops the runs that lost a resource, admits the waiting requests by priority, and runs the admitted skills. It only answers and records. It never chooses what to do next: that is the job of the tree or the plan.

The actuators refuse a command without that right. While the scheduler runs a skill, it opens a `WriterScope` with the lease of the run. The right comes from the lease and from nothing else: nobody can command in the name of another skill, because only the scheduler has its lease. The manager numbers the leases itself and never gives a number twice, so two holders are never taken for one another (`SkillScheduler::holder` says which skill holds a resource). A `JointGroup`, a `Motor` or a `MobileBase` guards its joints with its resource. The other actuators call `Actuator::checkWriter` first in each command: a `VacuumGripper` for its pump, a `Speaker` for its words, an actuator of a plugin for what it does. Each check goes to `ResourceManager::checkWrite`, which compares the holder of the resource with the current writer:

| Writer | May command |
|--------|-------------|
| The holder of a lease, in its `WriterScope` (a skill) | What it holds alone. A free resource that it did not declare is refused, and a shared one too |
| The code in no scope: a scenario logic, a test, a teach pendant | What nobody holds |
| The robot that puts a failed actuator in its safe state (`SafetyScope`; only `RobotRuntime` can open it) | Everything |

A refusal is a `std::logic_error`. Why does a skill not use a resource that is free? Suppose a skill `Inspect` declares the camera only, and moves the arm to see better. In a test, nobody uses the arm. On the robot, `Grasp` holds the arm on the same day, and the command fails. The check finds the mistake at the first test, and the message names `SkillSpec::resources`.

An exception is the right answer here, and not a `Result`. A command that goes around the scheduler is a mistake in the code, like an unknown joint name written in C++. Before this check, the leases were only advice: the scenario logic writes after the scheduler in a step, so its command replaced the command of the skill without any message.

## 🚪 Writes that are not checked

Some writes are free on purpose:

- A free resource stays writable for the code outside the skills. `WaveLogic` commands its joint from `act` and needs no lease, because no skill holds the arm. Such code asks `Actuator::isFree` when a skill may hold the device: the answers of a dialog wait for the end of the skill that speaks.
- A joint that no actuator drives has no resource, so nothing guards it.
- A scenario logic that wants to keep the joints for a while takes a lease itself (`resources.acquire`), and commands them in a `WriterScope(lease)`. The skills that need them then wait with the reason `Busy`, and the rest of the program is refused as well.
- The safe state of a failed actuator is written by the robot itself, whoever holds the actuator.
- The measures and the reset are written by the library and by the driver (`RobotIo::measureJoint`). They are not commands.

The check costs a few compares of integers, and reads no name.

## 🧩 A part and its whole

The robot of Reception has two groups of joints. `body` holds every joint, and `head` holds the two joints of the neck, so that the robot can look at a person without taking its whole body. A joint of the neck is then in two resources.

When an actuator guards a joint that another one guards too, their resources **overlap** (`ResourceManager::overlap`). Three rules follow:

- A lease on `head` is a conflict for `body`, and the other way round. A higher priority on `body` preempts the skill that holds `head`.
- The skill that holds `head`, or the one that holds `body`, may command the neck.
- A fault of `head` makes `body` unavailable. Only the head goes to its safe state: the arms keep their motors.

A `groups:` of the world file is something else: a short way to write several names (`ResourceManager::addGroup`). It adds no resource, so there is nothing to arbitrate between the group and its members.

An overlap does not go further. `head` and `left_arm` both overlap `body`, and two skills may hold them together. One skill may also ask for a part and its whole: the skill `Stop` asks for every actuator.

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

- All or nothing: a skill cannot ask for an arm only if it is free, and go on without it.
- A lease taken outside the scheduler is never preempted, by the emergency button neither. RobotIK itself takes none.
- No mix of commands: two skills cannot share a joint, even with compatible commands.
- The write check runs when the program runs, not when it compiles. A lease that gives a writable view of its joints would let the compiler refuse the mistake. It is planned if the check at run time is not enough.

## 🔗 Next

[The life of a skill run](09-skill-runs.md): what happens to a request from the queue to its end.
