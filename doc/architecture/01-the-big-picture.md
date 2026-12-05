# 🎼 The big picture

[⏫ Architecture](README.md)

A robot program needs many things: a model of the arm, a physics engine to test it without hardware, a 3D view, a way to decide what to do next, and a way to judge if the job was done. Good free libraries exist for most of these. RobotIK does not write them again. It connects them, and adds what none of them gives: one robot program that runs the same in a test, in a simulator and on a real robot.

![RobotIK has a robot API, an autonomy part and scenarios, on top of backends: Pinocchio, MuJoCo, Compages, and later hardware.](images/robotik-backends.svg)

## 🧰 The libraries and their jobs

Each library keeps its own job. RobotIK hides it behind one of its classes, so that a library can change without changing the robot programs.

| Library | Its job, in everyday words | RobotIK class in front of it |
|---------|----------------------------|------------------------------|
| [Pinocchio](https://github.com/stack-of-tasks/pinocchio) | Computes where the hand is from the angles of the joints, and the reverse (kinematics) | `Kinematics` |
| [MuJoCo](https://github.com/google-deepmind/mujoco) | Moves the bodies as the real world would: weight, speed, contacts (physics) | `MujocoBackend` |
| [Compages](https://github.com/Lecrapouille/Compages) | Keeps the list of the objects of the world, and draws them in 3D | `SceneView` |
| [BlackThorn](https://github.com/Lecrapouille/BlackThorn) | Runs behavior trees: "do this, then that, and if it fails do this other thing" | `SkillNodes.hpp` |
| [Kairos](https://github.com/PlanSys2/kairos) | Finds a list of actions that reaches a goal (planner) | `PlanningEngine` |
| OpenCV, AprilTag | Read images (only in some plugins) | the detectors used in some plugins |

## 🔁 Why this separation matters

The value of RobotIK is that the parts can change one by one. You can replace MuJoCo by a real robot without rewriting the scenario, the tree, the skills or the assertions. You can replace a simple colour detector by a neural network without touching the scenario. A test written on the first day still checks the robot program on the last day.

This has a cost: every part talks to the others through a narrow door, and some shortcuts are forbidden. The next pages show these doors, starting with the biggest ones: [the layers](02-the-layers.md).
