# 🗺 The big picture

[⏫ Architecture](README.md)

A driving school car has two sets of pedals. The student drives, and the teacher can see and correct everything. The student does not get the teacher's view of the road. RobotIK is built on the same idea. The robot program drives with what its sensors give it. The simulator and the test see the whole world, judge the result, and never give their view to the robot program.

This page says what RobotIK is made of, which libraries it uses, and why it is cut this way. The next pages go into each part.

## 🎯 What RobotIK must do

A robot program reads measurements, decides what to do and sends commands to the motors. It runs in a loop, many times per second. RobotIK wants this program to run unchanged in four places:

| Place | What moves the robot | Who judges the result |
|-------|----------------------|-----------------------|
| The 3D simulator (`robotik-sim`) | MuJoCo, a physics engine | you, by looking, and the assertions of the scenario |
| A test without a window (`robotik-run`, CI) | MuJoCo | the assertions, with an exit code |
| A reinforcement learning environment | MuJoCo, many copies at once | a reward computed from the simulated world |
| A real robot (planned) | the motors, through a driver | the people who watch it |

The hard part is the last row. On a real robot there is no simulated world, no 3D view and often no file system. The control loop must also finish in a fixed time at every period: this is the meaning of **real time** ([glossary](../reference/glossary.md)). So the code that runs on the robot must not depend on the code that only a simulator needs.

## 🧱 Three libraries, one direction

RobotIK is built as three shared libraries, and a fourth one on top for the 3D view. Each one uses only the libraries below it. What each library shows in its public headers, and which third parties it hides: [The layers at a glance](README.md#-the-layers-at-a-glance).

| Library | What it does | What it needs | Who links it |
|---------|--------------|---------------|--------------|
| `librobotik-runtime` | runs the robots: joints, sensors, actuators, kinematics, planned moves, the hardware interface | Pinocchio, Ruckig, the maths of Compages | a program that drives motors |
| `librobotik-autonomy` | decides: skills, beliefs, behavior trees, the PDDL planner, the dialog, the mission of a team | `librobotik-runtime`, BlackThorn, Kairos | a program that drives motors and decides, on real robots |
| `librobotik-simulation` | simulates and judges: physics, 3D scenes, cells, scenarios, assertions, plugins, learning | `librobotik-autonomy`, MuJoCo, the 3D world of Compages | the simulator, the command line, the plugins, the tests |
| `librobotik-viewer` | draws: the 3D view of a simulation, in a window or without a screen | `librobotik-simulation`, the renderer of Compages, OpenGL | the simulator, `robotik-example-view` |

The direction matters. The real-time library knows nothing about MuJoCo or the 3D world, so a program on a robot does not carry them. The simulation is a client of the two other libraries, in the same way that a motor driver will be. [The layers](02-the-layers.md) explains the parts inside each library. [The real-time core](14-the-real-time-core.md) explains what "runs on the robot" requires.

![The 3D simulator (with the 3D view of librobotik-viewer), the tests and Python programs (through the C API robotik-c) add a simulated world around the same decision and control code. A standalone program can run this code with a test driver. Drivers for physical motors and sensors are planned.](images/robotik-backends.svg)

Inside the libraries, the code is cut in layers that work alone. Read the next diagram from the bottom. Each layer names the class that a program opens to use it, with all the layers below:

![The layers of RobotIK from the bottom: the hardware abstraction (HAL) over MuJoCo or the drivers of the motors and sensors, the real-time robot (RobotTeam), autonomy (Mission), the optional dialog, and the scenarios (Simulation, StandaloneMission, StandaloneCell, StandaloneRobot), used by the 3D simulator, the tests and Python. A robot program uses Mission and RobotTeam directly.](images/stack.svg)

This diagram is the view of a user of RobotIK. [The layers](02-the-layers.md) gives the view of a contributor: the folders of the code, and which one may include which other.

## 🧰 The libraries that RobotIK uses

Good free libraries exist for most of the work. RobotIK does not write them again. It puts one of its own classes in front of each library, so that a library can change without a change in the robot programs.

| Library | Its job, in everyday words | RobotIK class in front of it | In which RobotIK library |
|---------|----------------------------|------------------------------|--------------------------|
| [Pinocchio](https://github.com/stack-of-tasks/pinocchio) | computes where the hand is from the angles of the joints, and the reverse (kinematics) | `Kinematics` | runtime |
| [Ruckig](https://github.com/pantor/ruckig) | plans a move that respects the limits of speed, acceleration and jerk | `planJointMove`, `MotionPlayer` | runtime |
| [BlackThorn](https://github.com/Lecrapouille/BlackThorn) | runs behavior trees: "do this, then that, and if it fails do this other thing" | `SkillNodes.hpp` | autonomy |
| [Kairos](https://github.com/PlanSys2/kairos) | finds a list of actions that reaches a goal (planner) | `PlanningEngine` | autonomy |
| [MuJoCo](https://github.com/google-deepmind/mujoco) | moves the bodies as the real world would: weight, speed, contacts (physics) | `MujocoBackend` | simulation |
| [Compages](https://github.com/Lecrapouille/Compages) | keeps the list of the objects of the world and draws them in 3D; its maths types are used everywhere | `RobotScene`, `SceneFeed` | simulation (maths: runtime) |
| OpenCV, ONNX Runtime | read images, run neural networks (only in some plugins) | the detectors and policies of the plugins | plugins |

## 📷 An example: one job, two camera failures

An arm must put a red cube in a box. Its wrist camera fails at the start, comes back at 1 second and fails again at 3 seconds. The [scenario](../../demos/PickAndPlace/scenarios/pick_and_place_faults.scenario.yaml) says when the camera fails. The [behavior tree](../../demos/PickAndPlace/scenarios/pick_and_place.bt.yaml) says how the arm reacts. The run passes. Why does the second failure change nothing?

![The wrist camera is unavailable until 1 second. The successful detection starts at 1.01 seconds. The camera fails again at 3 seconds. The arm uses the saved position and finishes at 9.05 seconds.](images/camera-faults.svg)

The tree asks for the detection **skill** (a piece of C++ that does one action). The skill needs the camera. The **scheduler** checks that the devices of a skill are available: while the camera is off, it refuses, and the tree tries again. At 1 second the camera is back and the detection succeeds. The robot keeps the position of the cube in its **beliefs** (what the robot thinks is true). At 3 seconds the arm already moves to the cube with this belief, and no later skill needs the camera.

Three parts of RobotIK answer three different questions in this run:

| Question | Who answers | From what | In which library |
|----------|-------------|-----------|------------------|
| Where should the arm reach? | the skill that moves the arm | the belief about the cube | autonomy |
| Where did the arm really move? | the backend (here MuJoCo) | the joint commands and the physics | runtime sends, simulation computes |
| Is the cube inside the box? | the assertion of the scenario | the true positions in the simulated world | simulation |

The last row is why the test is worth something. The robot can finish every action and still drop the cube outside the box. The scenario checks the true position, which the robot program never reads. On a real robot, the first two rows stay the same and the third one disappears.

To see these times yourself, build RobotIK ([Getting started](../tutorials/01-getting-started.md)) and run, from the repository root:

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/PickAndPlace/scenarios/pick_and_place_faults.scenario.yaml --trace
```

```text
  0.99 s  Detect(red_cube)  FAILED (unavailable: robot.wrist_camera)  (0 s)
  1.01 s  Detect(red_cube)  SUCCEEDED  (0.01 s)
...
[PASS] (< time 30)  (time = 9.05)
```

This scenario sets `perception: { fidelity: truth }`: the simulation copies the true position of the cube into the beliefs while the camera is available, and draws no camera picture. The run is the same with or without a window ([Simulated and real sensors](../concepts/12-simulated-and-real-sensors.md)). It tests the reaction to a camera that is off, not the detector. [See and grasp](../tutorials/09-see-and-grasp.md) tests the detector on real images.

## ⚖ Why this separation, and what it costs

The parts can change one at a time. You can replace MuJoCo by a real robot without a change in the scenario, the tree, the skills or the assertions. You can replace a colour detector by a neural network without a change in the scenario. A test written on the first day still checks the robot program on the last day.

The cost is discipline. Every part talks to the others through a narrow interface, and some shortcuts are forbidden: a skill cannot read the true position of the cube, even when it would make a demo easier. The build checks these rules (`make check-layers`, links with `--no-undefined`, `make rt-witness`), so a shortcut is a build error and not a review comment.

## 🔗 Next

[The layers](02-the-layers.md): the parts inside each library, and which part may use which.
