# 💡 Concepts

[⏫ Documentation](../README.md)

A concept page explains why: the problem, the idea that solves it, the choice that RobotIK made and what it costs. Read these pages when you want to understand, not when you want to do something now.

The pages are numbered in reading order. Each page uses the words of the pages before it. They follow the layers of a robot program from the bottom: first what the robot is and how its arm moves, then the parts that decide what it does.

## 🧱 The basics

1. [Robotics in ten minutes](01-robotics-in-ten-minutes.md): the words of robotics (joint, frame, TCP, kinematics, skill, behavior tree) and what RobotIK does with them. Start here if robotics is new to you.
2. [Worlds, scenarios and experiments](02-worlds-scenarios-experiments.md): why a run is described by three files, and the difference between the truth, the description and the beliefs.
3. [Tools and frames](03-tools-and-frames.md): flange, `tool0`, `tool_mount`, TCP, why the robot and the tool stay two files, and how to change the tool.

## 🦾 Move the arm

These pages are about the robot layer: the code that runs on the robot and moves its joints. Read them in order: the teach pendant shows the problem with your hands, the next two pages explain what happens inside.

4. [The teach pendant](04-teach-pendant.md): move a robot by hand, save positions (waypoints) and replay them with a smooth move.
5. [Waypoints and trajectories](05-waypoints-and-trajectories.md): the two kinds of target (joint values or a pose), how a trajectory is replayed, and how a taught motion goes into a scenario.
6. [Joint and linear moves](06-joint-and-linear-moves.md): the two paths of an arm (MoveJ, MoveL), the time law under speed, acceleration and jerk, why the whole move is planned before the arm moves, and blending.

## 🧭 Decide what to do

Three layers decide what the robot does. Each one is optional and sits on the one below it. Skills are always there: they are the actions of the robot. A behavior tree chooses the skills in an order that you write. A planner writes this order for you from a goal, and runs it as a tree. A language model turns the words of a person into a goal or a skill, and never drives the motors. Stop at the layer that your job needs.

![The decision layers from the top: an optional language model turns a request into a goal, an optional planner turns a goal into actions, a behavior tree orders the skills, and the skills command the robot.](images/decision-stack.svg)

7. [Skills, the scheduler and behavior trees](07-skills-and-behavior-trees.md): who decides what to do, who decides if it can run now, and who knows how.
8. [The PDDL planner](08-pddl-planner.md): a goal instead of a behavior tree, how a plan runs, and its limits.
9. [Talking to the robot](09-talking-to-the-robot.md): a language model fills a form from what a person says, the robot asks for what is missing, and the skills and the planner do the work.

## 👀 Perceive and work together

10. [Perceiving people](10-perceiving-people.md): from the camera images to beliefs about people: find them, measure how far they are, follow them, tell who they are, and hear them.
11. [Cells and factories](11-cells-and-factories.md): the context of a cell without a robot, the devices fixed to a cell, and a factory of cells joined by buffers, with its cycle time (a flowshop).
12. [Simulated and real sensors](12-simulated-and-real-sensors.md): the perception level of the scenario decides where the simulator gives the information, so a window never changes a run; a real camera in a simulated world; what changes on a real robot.

## 🎩 Put it together

13. [A role instead of a script](13-roles.md): say what the robot is for; the mission plans, asks and goes back to its place by itself.
14. [Which piece for which job](14-which-piece-for-which-job.md): skill, tree, planner, rule or language model: which one to take, where to write it, and how to organise the files of a project.

The inside of RobotIK (layers, backends, resources, who owns which state) is explained in its own folder: [Architecture](../architecture/README.md).
