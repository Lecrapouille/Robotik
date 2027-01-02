# 🧭 Guides

[⏫ Documentation](../README.md)

A guide gives the steps of one task in a plugin that already exists. The guides expect that you know the [tutorials](../tutorials/README.md). For the reasons behind a choice, read the linked [concepts](../concepts/README.md).

Scenarios:

- [Design a scenario](design-a-scenario.md): from a question to a verdict. Which key answers which part of the question, then run it, break it on purpose, and turn it into a family of runs.

Robots and tools:

- [Command a joint with or without robotik-gen](command-a-joint.md) shows how to reuse a controller and choose between an axis, a posture and an array.
- [Mount a tool on a robot](mount-a-tool.md): the world file of a robot with a tool, and how to check the heights of its frames.
- [Measure and check the moves of an arm](measure-arm-moves.md): the acceleration, jerk and tracking error metrics, where to write their limits, and how to find the cause of a peak.
- [Size the motors of an arm](size-arm-motors.md): the torque against gravity, the inertia, the peak and RMS torque of a cycle, the gearbox ratio, and where the results go in RobotIK.
- [Share 3D models in an asset pack](share-3d-models.md): a versioned folder of URDF files and meshes that several plugins use, and how to read its errors.
- [Show a simulation in a window](show-a-simulation-in-a-window.md): the 3D scene of robotik-sim in a plain window, from a loop of your program, and pictures taken without a screen.
- [Calibrate a robot](calibrate-a-robot.md): measure the errors of the encoders of one machine, and refuse the file of another one.
- [Compile a robot into its program](compile-a-robot.md): `robotik-gen` writes C++ from the world file during the build, for a program without YAML.
- [Run a mission without the simulator](run-a-mission-without-the-simulator.md): a team of robots with a driver instead of a physics engine, a mission and a skill, linked with `librobotik-autonomy` and `librobotik-runtime` only.

Skills and trees:

- [Write a skill that moves to an object](write-a-skill.md): read where the robot believes the object is, and reuse `MoveTCPSkill` to go there.
- [Give arguments to a skill from the tree](write-tree-nodes.md): write a tree node that reads a value of the tree and gives it to a skill.
- [Inject a fault and recover from it](recover-from-a-fault.md): break a device during a run, and make the tree react.

Learning and demos:

- [Install the Pollen MicroDuck simulator](install-microduck-simulator.md): run the official services and policies against MuJoCo before connecting them to RobotIK.
- [Build reinforcement learning environments](reinforcement-learning.md): environments, spaces, the end of an episode, many environments at a time. RobotIK gives the environments; the learning algorithm is yours.
- [Write a good demo](write-a-good-demo.md): one question, one plugin, and assertions that answer it.
