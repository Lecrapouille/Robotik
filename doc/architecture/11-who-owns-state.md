# 🔑 Who owns which state

[⏫ Architecture](README.md)

In a shared house, if two people each keep their own shopping list, the house soon has two bottles of milk and no bread. A robot program goes wrong in the same way when two parts keep their own copy of the world and each one changes it. In RobotIK, each kind of data has one writer. The others read it, or read a copy that the writer refreshes.

| Data | Lives in | Written by | Read by |
|------|----------|------------|---------|
| Physics: free bodies, contacts, the joints of a simulated robot | the backend (`RobotBackend` for the joints, `PhysicsWorld` for the bodies and contacts) | the physics step, from the commands of the actuators | `RoboticCell::syncBodies`, which copies the body poses; the robot, which reads its joints |
| Joint positions | the `JointSet` of each robot | the backend after each step (by hand when the robot has no physics) | the skills through `RobotContext`; Pinocchio, for the frame poses (`getWorldPose`) |
| Ground truth of the objects | the Compages objects of the `RoboticCell` | `syncBodies` (a copy of the physics), the grasp models (an object carried by a gripper), the reset (an object without a body) | `RoboticCell::requirePose`, `RoboticCell::requireQuery`, the conditions, the 3D view |
| Description | `CellDesc` (what exists) and `SimulatedMissionSpec` (what to do) | the YAML files or the C++ program, before the run; read only after | the scenario logic (`requireDescribedPose`, `requireTrajectory`), the planner (the entities with a `kind` are its objects) |
| Beliefs | `Beliefs` | the perception (detectors); `SimulatedMission` at the `truth` and `noisy_truth` fidelity; the priors of the description at each reset | the skills, the PDDL observers, the scenario logic when it decides |
| Holders of the resources | the `ResourceManager` | the scheduler (the leases of the skills), a scenario logic that takes a lease | the actuators, before each command; the interface |
| Symbolic facts (`(in red_cube box)`) | nowhere: the observers compute them from the beliefs when the planner asks | — | the planner and the plan executor |

## 🧮 Why the facts are kept nowhere

The last row is a choice. A list of symbolic facts kept next to the beliefs would move away from them: a plan would then go on with a fact that the camera no longer sees. Computed again at each question, a fact is never older than the belief it comes from. The cost is one call of the observer per question.

## 🪞 The 3D world is a copy

The cell copies body poses and joint measurements into the Compages world before the sensors sample. The 3D view and the assertions read this world. A simulated range scanner can also detect boxes that have no physics body. Skills receive the resulting measurements through the robot API.
