# 🎓 Tutorials

[⏫ Documentation](../README.md)

A tutorial teaches by doing. Follow the steps in order: each one gives a result that you can see. You do not need any robotics background. If a word is new, look in the [glossary](../reference/glossary.md).

1. [Getting started](01-getting-started.md): build RobotIK, watch a robot in the simulator, run the same scenario without a window, break a test on purpose, run an experiment. About 20 minutes, most of it compilation.
2. [Four small programs, one per layer](02-four-small-programs.md): move a joint, drop a cube next to an arm, run a skill, then load a scenario, each time in a few lines of C++.
3. [A cube in a box](03-a-cube-in-a-box.md): add objects to a world, write an assertion, and see what a seed changes. YAML only.
4. [Your first plugin](04-your-first-plugin.md): what a plugin is, how a host loads it, and the smallest scenario logic. Change its C++ code and see the verdict change.
5. [Move the arm](05-move-the-arm.md): command one joint, then reach a point with inverse kinematics.
6. [A skill and a behavior tree](06-skills-and-a-behavior-tree.md): write a skill, register it with its resources, and give the order of the skills in a tree.
7. [Your own plugin](07-your-own-plugin.md): write a plugin from zero, build it, run it, change its robot, and bring your own robot (URDF and STL meshes).
8. [A planned pick and place](08-a-planned-pick-and-place.md): give a goal instead of a behavior tree, read the PDDL domain, and watch the planner plan again after a fault.
9. [See and grasp](09-see-and-grasp.md): from the camera to the grasp. Add noise to the beliefs, and find the error that makes the grasp fail.
10. [Find the bottleneck of a cell](10-find-the-bottleneck.md): measure the cycle time of a cell, see which machine limits it and which one to buy, why a conveyor must not be the limit, and check that a GRAFCET cannot block.
11. [A robot that talks](11-a-robot-that-talks.md): a language model answers a visitor, asks for a missing name and sends the arm home. First with a script, then with a model on your computer or Claude.
12. [A real camera](12-a-real-camera.md): a USB webcam gives the images and a face detector finds you, first without a robot, then on a simulated arm that turns to look at you. The first step to the hardware.

13. [A robot that reasons](13-a-robot-that-reasons.md): 20 lines of C++, a goal, one rule and a dialog. A planner finds the steps, Prolog says where things go, and the robot asks for what it does not know.

Tutorials 4 to 6 read the HelloWorld plugin, one lesson each. Tutorial 7 uses all of them to write a new plugin.

After the tutorials, the [guides](../guides/README.md) give the steps of one task, and the [concepts](../concepts/README.md) explain why RobotIK works the way it does.
