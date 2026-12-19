# 📚 RobotIK documentation

[Open the simulator in your browser](https://lecrapouille.github.io/Robotik/robotik-sim.html) to see a robot at work. For MicroDuck, HumanoidWalk or a connection to a large language model, use the [Linux desktop version](tutorials/01-getting-started.md). See [what runs in the browser](tutorials/01-getting-started.md#-the-browser-version).

If words like *joint*, *frame* or *gripper* are new to you, read [Robotics in ten minutes](concepts/01-robotics-in-ten-minutes.md). It requires no code.

## 🧭 Choose a starting point

| I want to… | Start here | Then try |
|---|---|---|
| Change a test without compiling | [A cube in a box](tutorials/03-a-cube-in-a-box.md) | [Vary the starting conditions](reference/experiment-file.md) |
| Write a robot program in C++ | [Four small programs](tutorials/02-three-programs.md) | [Move an arm](tutorials/05-move-the-arm.md) |
| Add my own behavior | [Your first plugin](tutorials/04-your-first-plugin.md) | [Write a skill and run it in a tree](tutorials/06-skills-and-a-behavior-tree.md) |
| Find out why a grasp failed | [See and grasp](tutorials/09-see-and-grasp.md) | [Disable the camera and recover](guides/recover-from-a-fault.md) |
| Give the robot a goal | [A planned pick and place](tutorials/08-a-planned-pick-and-place.md) | [Ask the robot in words](tutorials/11-a-robot-that-talks.md) |
| Connect a real sensor | [A USB camera](tutorials/12-a-real-camera.md) | [How the robot perceives people](concepts/09-perceiving-people.md) |
| Coordinate several robots | [Two arms sharing a task](case-studies/dual-arm.md) | [Cells and factories](concepts/10-cells-and-factories.md) |
| Connect another simulator | [Install Pollen's MicroDuck simulator](guides/install-microduck-simulator.md) | [Control the simulated duck](../demos/MicroDuck/README.md#-control-the-official-pollen-simulator) |
| Connect a simulator from Python | [PyRobotIK](https://github.com/Lecrapouille/PyRobotik) | [RobotIK's external simulator protocol](reference/external-simulator.md) |
| Train a robot | [Build a learning environment](guides/reinforcement-learning.md) | [Pick and place with reinforcement learning](case-studies/pick-and-place-rl.md) |
| Run a mission on a robot without the simulator | [Run a mission without the simulator](guides/run-a-mission-without-the-simulator.md) | [The real-time core](architecture/14-the-real-time-core.md) |
| Change RobotIK itself | [The big picture](architecture/01-the-big-picture.md) | [Documentation tools and check scripts](tools/README.md) |

## 📖 Browse by topic

- [Tutorials](tutorials/README.md) walk through working examples in order.
- [Guides](guides/README.md) give the steps for a particular task in an existing project.
- [Concepts](concepts/README.md) explain how robots sense, decide and move.
- [Case studies](case-studies/README.md) connect each demo to its code, scenarios and tests.
- [Architecture](architecture/README.md) explains how the libraries work together and where their responsibilities end.
- [Reference](reference/README.md) covers the file formats, [C++ API](reference/api/README.md) and [glossary](reference/glossary.md).
