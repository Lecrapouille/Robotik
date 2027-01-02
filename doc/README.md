# 📚 RobotIK documentation

[Open the simulator in your browser](https://lecrapouille.github.io/Robotik/robotik-sim.html) to see a robot at work. For MicroDuck, HumanoidWalk or a connection to a large language model, use the [Linux desktop version](tutorials/01-getting-started.md). See [what runs in the browser](tutorials/01-getting-started.md#-the-browser-version).

If words like *joint*, *frame* or *gripper* are new to you, read [Robotics in ten minutes](concepts/01-robotics-in-ten-minutes.md). It requires no code.

## 🧭 Choose a starting point

| I want to… | Start here | Then try |
|---|---|---|
| Change a test without compiling | [A cube in a box](tutorials/03-a-cube-in-a-box.md) | [Design a scenario](guides/design-a-scenario.md) |
| Write a robot program in C++ | [Four small programs](tutorials/02-four-small-programs.md) | [Move an arm](tutorials/05-move-the-arm.md) |
| Add my own behavior | [Your first plugin](tutorials/04-your-first-plugin.md) | [Write a skill and run it in a tree](tutorials/06-skills-and-a-behavior-tree.md) |
| Find out why a grasp failed | [See and grasp](tutorials/09-see-and-grasp.md) | [Disable the camera and recover](guides/recover-from-a-fault.md) |
| Give the robot a goal | [A planned pick and place](tutorials/08-a-planned-pick-and-place.md) | [Ask the robot in words](tutorials/11-a-robot-that-talks.md) |
| Make a robot that plans, deduces and talks, in a few lines | [A robot that reasons](tutorials/13-a-robot-that-reasons.md) | [A role instead of a script](concepts/13-roles.md) |
| Know which piece to use, and organise my project | [Which piece for which job](concepts/14-which-piece-for-which-job.md) | [How a mission decides](architecture/16-how-a-mission-decides.md) |
| Connect a real sensor | [A USB camera](tutorials/12-a-real-camera.md) | [How the robot perceives people](concepts/10-perceiving-people.md) |
| Coordinate several robots | [Two arms sharing a task](case-studies/dual-arm.md) | [Cells and factories](concepts/11-cells-and-factories.md) |
| Connect another simulator | [Install Pollen's MicroDuck simulator](guides/install-microduck-simulator.md) | [Control the simulated duck](../demos/MicroDuck/README.md#-control-the-official-pollen-simulator) |
| Connect a simulator from Python | [PyRobotIK](https://github.com/Lecrapouille/PyRobotik) | [RobotIK's external simulator protocol](reference/10-external-simulator.md) |
| Train a robot | [Build a learning environment](guides/reinforcement-learning.md) | [Pick and place with reinforcement learning](case-studies/pick-and-place-rl.md) |
| Correct the encoders of one machine, and check that it is the right one | [Calibrate a robot](guides/calibrate-a-robot.md) | [Backends](architecture/07-backends.md) |
| Put the robot of a world file in a program without YAML | [Compile a robot into its program](guides/compile-a-robot.md) | [The real-time core](architecture/14-the-real-time-core.md) |
| Run a mission on a robot without the simulator | [Run a mission without the simulator](guides/run-a-mission-without-the-simulator.md) | [The real-time core](architecture/14-the-real-time-core.md) |
| Change RobotIK itself | [The big picture](architecture/01-the-big-picture.md) | [Documentation tools and check scripts](tools/README.md) |

## 📖 Browse by topic

- [C++ examples](examples/README.md) start with a joint inventory and a simulated movement.
- [Tutorials](tutorials/README.md) walk through working examples in order.
- [Guides](guides/README.md) give the steps for a particular task in an existing project.
- [Concepts](concepts/README.md) explain how robots sense, decide and move.
- [Roadmap of the missions](roadmap-missions.md) says what is done, what comes next and why.
- [Case studies](case-studies/README.md) connect each demo to its code, scenarios and tests.
- [Architecture](architecture/README.md) explains how the libraries work together and where their responsibilities end.
- [Reference](reference/README.md) covers the files of a plugin in the order they name each other (plugin, world, asset packs, scenario, behavior tree, planner, story, experiment, factory, another simulator), the [C++ API](reference/api/README.md) and the [glossary](reference/glossary.md).

## 🎨 Read the diagrams

The diagrams of the documentation use the same colours, so a colour tells what a box is before you read it:

| Colour | Meaning | Examples |
|--------|---------|----------|
| ![orange](images/colours/orange.svg) orange | the code that you write | a skill, a scenario logic, a plugin, a detector of a demo |
| ![violet](images/colours/violet.svg) violet | the files that you write | a world, a scenario, a behavior tree, a PDDL domain, a goal |
| ![green](images/colours/green.svg) green | RobotIK code that runs on the robot as in the simulator | the robot control (`librobotik-runtime`), the decisions (`librobotik-autonomy`) |
| ![blue](images/colours/blue.svg) blue | RobotIK; a box filled with blue exists only in simulation | the simulated world, the scenarios, the 3D view, the C interface |
| ![grey](images/colours/grey.svg) grey | a library that RobotIK uses | MuJoCo, Pinocchio, Kairos, BlackThorn, Compages |
| ![white](images/colours/white.svg) white | outside RobotIK | a person, a request, a program that uses RobotIK |
| ![dashed border](images/colours/dashed.svg) dashed border | planned, not done yet | a hardware driver |
| ![red](images/colours/red.svg) ![light green](images/colours/light-green.svg) red, light green | a failure, a success or the truth | a failed skill, a passed check |

An arrow goes from the part that calls, sends or uses to the part that is called, receives or is used. A plain line without a head joins a part to the parts below it, which it uses. A dashed arrow is a path taken again (plan again, try again).

Each diagram ends with the line *Colours and arrows: doc/README.md, Read the diagrams*, which points here. The diagrams are SVG files drawn by a script: [Draw a diagram](tools/README.md#-draw-a-diagram) explains how to change one.
