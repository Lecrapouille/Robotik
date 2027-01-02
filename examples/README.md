# 🧪 RobotIK C++ examples

[⏫ RobotIK](../README.md)

## ▶ Move the shoulder of a simulated arm

After the [Linux setup](../doc/tutorials/01-getting-started.md#-build), run these commands from the repository root. The paths assume a GCC debug build.

```bash
make robotik-example-joint
build=build/linux-gcc-debug
"$build/bin/robotik-example-joint"
```

The program prints the measured angle and the target. They should agree within 0.02 rad. Change `0.3_rad` in `01-MoveJoint.cpp`, rebuild and run it again.

## 🧭 Choose a lesson

[Motion and sensors](#-move-a-robot-and-read-its-sensors) · [Missions](#-build-a-world-and-run-a-mission) · [Planning](#-plan-and-learn) · [Drivers and faults](#-test-drivers-and-faults-on-your-computer) · [Viewer](#-run-a-scenario)

Each file has its own `main`. For example, the suffix `ways` means `make robotik-example-ways` and `"$build/bin/robotik-example-ways"`. See [examples.mk](examples.mk) for libraries and generated headers.

### 🦾 Move a robot and read its sensors

Lessons 01 and 02 use the same [axis commands](../doc/reference/api/joints.md). Choose 01 if you know the robot at build time or 02 if the program discovers it at startup.

| Source | Suffix | What to look for |
|---|---|---|
| [01 MoveJoint](01-MoveJoint.cpp) | `joint` | Compare the target and the angle of the [shoulder](robots/worlds/arm6.world.yaml) |
| [02 CommandJoints](02-CommandJoints.cpp) | `ways` | How to find an axis once without a generated header |
| [03 ForwardKinematics](03-ForwardKinematics.cpp) | `fk` | Why the arm traces an arc and the Cartesian robot moves in a line |
| [04 InverseKinematics](04-InverseKinematics.cpp) | `ik` | Which joint angles put the tool at a given point |
| [05 FollowTrajectory](05-FollowTrajectory.cpp) | `trajectory` | How [two sets of limits and gains](../doc/guides/measure-arm-moves.md#-compare-two-moves) change the same motion |
| [06 ReadSensor](06-ReadSensor.cpp) | `sensor` | The first inertial measurement arrives 20 ms late |
| [07 MoveStraight](07-MoveStraight.cpp) | `straight` | How far the tool strays from a straight line |

### 🏭 Build a world and run a mission

Start with 08 to compare C++ and YAML. For the difference between a robot, a cell and a mission, see [Four small programs](../doc/tutorials/02-four-small-programs.md).

| Source | Suffix | What to look for |
|---|---|---|
| [08 DropCube](08-DropCube.cpp) | `cell` | The same cube falling in two descriptions of the world |
| [09 DriveBase](09-DriveBase.cpp) | `base` | The base uses a lidar to stop near a wall |
| [10 FindWithCamera](10-FindWithCamera.cpp) | `camera` | Blue pixels give the position of a cube |
| [11 RunSkill](11-RunSkill.cpp) | `skill` | A skill moves the shoulder within a deadline |
| [12 WriteSkill](12-WriteSkill.cpp) | `write-skill` | Two runs of the same [Wave skill](Wave.hpp) |
| [13 TwoRobots](13-TwoRobots.cpp) | `two-robots` | Two arms mirror each other in [one cell](robots/worlds/two_arms.world.yaml) |
| [14 RecoverFromFault](14-RecoverFromFault.cpp) | `fault` | A failed skill runs again after repair |
| [15 BehaviorTree](15-BehaviorTree.cpp) | `tree` | A sequence calls Home, Wave, then Home |
| [16 RunScenario](16-RunScenario.cpp) | `scenario` | The verdict of the [HelloWorld scenario](#-run-a-scenario) |

### 🧠 Plan and learn

| Source | Suffix | What to look for |
|---|---|---|
| [17 PlanAndReplan](17-PlanAndReplan.cpp) | `replan` | [The robot rejects an outdated plan](../doc/concepts/08-pddl-planner.md#-a-change-of-starting-point) |
| [18 LearnFact](18-LearnFact.cpp) | `learn` | [Why the pear needs a second attempt](../doc/tutorials/13-a-robot-that-reasons.md#-the-same-robot-without-a-plugin) |
| [19 AskHuman](19-AskHuman.cpp) | `ask` | Add `--interactive` and answer `blue_cube` to change the choice without a server |
| [20 LearningEnvironment](20-LearningEnvironment.cpp) | `learning` | Compare the reward of a fixed policy with random actions |

### 🔌 Test drivers and faults on your computer

These programs use software drivers. No physical robot is required. The [driver code](common) is separate from the lessons.

| Source | Suffix | What to look for |
|---|---|---|
| [21 CustomBackend](21-CustomBackend.cpp) | `backend` | An ideal servo reports the target in one cycle |
| [22 Teleoperate](22-Teleoperate.cpp) | `teleop` | Two SO-101 arms match joint angles with different gears |
| [23 SameMission](23-SameMission.cpp) | `same-mission` | One mission runs in simulation and with a driver |
| [24 CompiledRobot](24-CompiledRobot.cpp) | `compiled-robot` | A [compiled model](../doc/guides/compile-a-robot.md) drives four wheels |
| [25 CalibrateRobot](25-CalibrateRobot.cpp) | `calibrate` | A different machine fails the [calibration check](../doc/guides/calibrate-a-robot.md) |
| [26 RecoverHardware](26-RecoverHardware.cpp) | `recover` | The arms align gradually after a cable fault and acknowledgement |
| [27 DegradedMode](27-DegradedMode.cpp) | `degraded` | The greeting changes when a device fails |

## 🎬 Run a scenario

Lesson 16 checks the result without a window. [28 ViewScenario](28-ViewScenario.cpp) (suffix `view`) opens the same scenario in a window and needs a display.

```bash
make robotik_hello_world robotik-example-scenario robotik-example-view
build=build/linux-gcc-debug
hello="$build/lib/robotik/plugins/HelloWorld/scenarios/hello.scenario.yaml"
"$build/bin/robotik-example-scenario" "$hello"
"$build/bin/robotik-example-view" "$hello"
```

## ✅ Check all 27 lessons without a window

Run `make check-examples` from the repository root. If you set `PLUGINS`, include `HelloWorld`. Make stops at the first failure.

- Lessons 05, 06 and 10 print the paths of their output files. Pass a directory as the first argument to save them there.
- Lesson 10 needs OpenGL through EGL. For software rendering with Mesa, try `LIBGL_ALWAYS_SOFTWARE=1 make check-examples`.
- Lesson 18 reads the [Sorter files](../doc/tutorials/Sorter). Keep the repository root as the working directory.
