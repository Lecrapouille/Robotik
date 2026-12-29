# 🔑 Who owns which state

[⏫ Architecture](README.md)

In a shared house, if two people each keep their own shopping list, the house soon has two bottles of milk and no bread. A robot program goes wrong in the same way when two parts keep their own copy of the world and each one changes it: the copies drift apart, and nobody knows which one is right. In RobotIK, each kind of data has **one writer**. The others read it, or read a copy that the writer refreshes at a known moment of the step.

This page lists the writer of each kind of data, explains how the code makes the rule hard to break, and follows one value through a step.

## 📋 The writer of each kind of data

| Data | Lives in | Written by | Read by |
|------|----------|------------|---------|
| Physics: free bodies, contacts, the joints of a simulated robot | the backend (`RobotBackend` for the joints, `PhysicsWorld` for the bodies and contacts) | the physics step, from the commands of the actuators | `RoboticCell::syncBodies`, which copies the body poses; the robot, which reads its joints |
| Joint positions and speeds | the `JointSet` of each robot | the backend, in `read`, through `RobotIo::measureJoint` (by hand when the robot has no backend) | the skills through `RobotContext`; Pinocchio, for the frame poses (`getWorldPose`) |
| Joint targets and modes | the `JointSet` of each robot | the actuators, called by the skill that holds their resource | the backend, in `write` |
| Sensor readings | each sensor (`TypedSensor`) | the sensor itself in `sense`, from the simulation or its driver (`SensorSource`) | the skills and the detectors (read only) |
| Ground truth of the objects | the Compages objects of the `RoboticCell` | `syncBodies` (a copy of the physics), the grasp models (an object carried by a gripper), the reset (an object without a body) | `RoboticCell::requirePose`, `RoboticCell::requireQuery`, the conditions, the 3D view |
| Description | `CellDesc` (what exists) and `SimulatedMissionSpec` (what to do) | the YAML files or the C++ program, before the run; read only after | the scenario logic (`requireDescribedPose`, `requireTrajectory`), the planner (the entities with a `kind` are its objects) |
| Beliefs | `Beliefs` | the perception (detectors); `SimulatedMission` at the `truth` and `noisy_truth` fidelity; the priors of the description at each reset; the skills (the label of a held object) | the skills, the PDDL observers, the scenario logic when it decides |
| Holders of the resources | the `ResourceManager` | the scheduler (the leases of the skills), a scenario logic that takes a lease, the runtime (failed resources) | the actuators, before each command; the interface |
| Symbolic facts (`(in red_cube box)`) | nowhere: `Knowledge` computes them from the beliefs when somebody asks | — | the planner, the recipes, `keep`, the assertions `(believed ...)`, a GRAFCET, the language model |
| Goals and their order | the `Agenda` of the mission | `Mission::submit` and `cancel`, the dialog through them, the `Supervisor` | `getDiagnostics().agenda` (read only) |
| What a person said | `Beliefs::getTold` | `Mission::learn` | `Knowledge` |

## 🔒 How the code keeps one writer

A rule in a table is soon broken. Each row above is protected by the types or by the build, so that a second writer is a compile error or an exception, not a silent bug.

The measures are written only by `RobotRuntime`. The `Robot` that a skill gets has read-only sensors (`getSensors()` gives `const` references), and the methods that write a measure (`measureJoint`, `measureHolding`, `measureBase`) are reached only through the runtime, which is a `friend` of `Robot`. A skill that tries to write a joint position does not compile. `tests/Robot/TestSkillAccess.cpp` checks it.

The truth is out of reach of the decisions. `RoboticCell` is in the simulation library, and `make check-layers` compiles `Autonomy/` and `Mission/` without its headers ([The layers](02-the-layers.md#-the-build-checks-the-floors)). A skill cannot call `requirePose`, because the function does not exist for it.

The commands go through a holder. An actuator calls `ResourceManager::checkWrite` before each command: if another owner holds the resource, or if a skill did not reserve it, it throws `std::logic_error`. Only the skill that the scheduler admitted can move the arm. The safety writer (`SAFETY`, used by `RobotRuntime::secure`) passes in all cases, so a failed actuator always reaches its safe state ([Resources](08-resources.md)).

Each belief says where it comes from. A `WorldObject` of the beliefs carries a `BeliefSource`: `Prior` (told by the scenario logic), `Sensed` (seen by the perception), `NoisyTruth` or `Truth` (a mock written by the simulation), `Carried` (moved by the skill of the robot that carries it: the robot knows where it put the object on itself, no sensor saw it there). A robot does not use it to decide, but a run report and a test can tell a real detection from a mock ([Truth and belief](10-truth-and-belief.md)).

## 🔁 One value through one step

Follow the position of the cube in the pick-and-place demo, in one step of 10 ms:

```mermaid
sequenceDiagram
    participant MJ as MuJoCo (physics)
    participant Cell as RoboticCell (truth)
    participant Cam as Camera and detector
    participant Bel as Beliefs
    participant Skill as Approach skill
    Skill->>MJ: joint targets (write)
    MJ->>MJ: advance 10 ms
    MJ->>Cell: syncBodies: true pose of the cube
    Cell->>Cam: the scene is drawn from the true poses
    Cam->>Bel: observe("red_cube", seen position)
    Bel->>Skill: next step: where the robot believes the cube is
    Cell-->>Cell: assertions read the true pose (never the skill)
```

The cube has three values at the same instant: its true pose in MuJoCo and its copy in the cell, its seen pose in the beliefs, and its described pose in `CellDesc`. Each has one writer, and the order of the step says when each copy is refreshed. The skill reads only the belief; the assertion reads only the truth.

## 🧮 Why the facts are kept nowhere

The last row of the table is a choice. A list of symbolic facts kept next to the beliefs would move away from them: a plan would then go on with a fact that the camera no longer sees. Computed again at each question, a fact is never older than the belief it comes from. The cost is one call of the observer per question; observers are small functions that read a few beliefs. The answers of one decision are shared: a rule that reads the same fact for ten objects calls its observer once.

## 🪞 The 3D world is a copy

The cell copies body poses and joint measurements into the Compages world before the sensors sample. The 3D view and the assertions read this world. A simulated range scanner can also detect boxes that have no physics body. Skills receive the resulting measurements through the robot API, never the world itself.

The copy is refreshed at three moments only: in `RoboticCell::step`, after the robots read their measures; after a reset of the cell; and when the cell is built. A program that moves a robot outside a step (`RobotRuntime::hold`) must refresh the scene of a `StandaloneRobot` itself ([The robot](05-the-robot.md)).

## 🚧 Limits

- The beliefs have no writer rule in the code: any code that has `Beliefs&` can write. In practice only the perception, the skills and the simulated mission get it.
- A scenario logic can take a lease of a resource and command an actuator. It is useful for tests, but it bypasses the scheduler's priorities.

## 🔗 Next

[Hosts and plugins](12-hosts-and-plugins.md): which program starts the run, and how a plugin enters it.
