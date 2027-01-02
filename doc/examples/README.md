# 🧪 RobotIK C++ examples

[⏫ Documentation](../README.md)

## ▶ Start with a simulated arm

These programs are small: each file has its own `main` and shows one idea. Almost all of them run a simulation, so you need no robot. Step 8 shows what changes with a real one.

After the [Linux setup](../tutorials/01-getting-started.md#-build), run these commands from the repository root. The paths assume a GCC debug build.

```bash
make robotik-example-inspect robotik-example-joint
build=build/linux-gcc-debug
"$build/bin/robotik-example-inspect"
"$build/bin/robotik-example-joint"
```

The first program prints the joints of the arm, their limits, and the names that you can use. The second one moves the shoulder, then prints the measured angle and the target. They should agree within 0.02 rad. Change `0.3_rad` in `02-MoveJoint.cpp`, rebuild and run it again.

## 🧭 Choose where to go next

The lessons go from one joint to a whole robot, in the order of their numbers.

| Step | Lessons | You learn to |
|---|---|---|
| 1. [Command a joint](#-1-command-a-joint) | 01 to 04 | Know the robot, open it, give a target and read the result |
| 2. [Move the arm](#-2-move-the-arm) | 05 to 08 | Place the tool and choose its path |
| 3. [Build a world and sense it](#-3-build-a-world-and-sense-it) | 09 to 12 | Add objects, and use an IMU, a lidar and a camera |
| 4. [Write skills](#-4-write-skills) | 13 to 16 | Give a name to a movement, run two at once and handle a fault |
| 5. [Chain the skills](#-5-chain-the-skills) | 17 to 19 | Put skills in a sequence and check a whole run |
| 6. [Plan from a goal](#-6-plan-from-a-goal) | 20 to 22 | Let the robot find the sequence, or ask a person |
| 7. [Score a policy](#-7-score-a-policy) | 23 | Prepare a simulation for reinforcement learning |
| 8. [Prepare a real robot](#-8-prepare-a-real-robot) | 24 to 30 | Replace the simulator by a driver and survive its faults |

You do not need all of them. After step 1:

- To drive motors, do steps 2 and 8.
- To write the behavior of a robot, do steps 3 to 6.
- To train a policy, do steps 3 and 7.

Each file has its own `main`. In the tables, the suffix `ways` means `make robotik-example-ways` and `"$build/bin/robotik-example-ways"`. See [examples.mk](examples.mk) for libraries and generated headers.

## 🎯 1. Command a joint

Start with **01**: it lists what the arm has. Then read the three operations of **02**. `arm.shoulder().moveTo(0.3_rad)` stores a target. `scene->run(4.0_s)` makes the simulated time pass, and the motor moves. `arm.shoulder().position()` reads the encoder. Try a shorter run to see why the last check matters.

| Source | Suffix | What to look for |
|---|---|---|
| [01 InspectRobot](01-InspectRobot.cpp) | `inspect` | The names, the units and the limits of the six joints. `shoulder` is `joint2` |
| [02 MoveJoint](02-MoveJoint.cpp) | `joint` | The shoulder reaches 0.3 rad within 0.02 rad |
| [03 CommandJoints](03-CommandJoints.cpp) | `ways` | A target, a slower one, 100 references, a speed, a torque |
| [04 OpenRobot](04-OpenRobot.cpp) | `open` | The same arm opened in four ways. Without physics, a command has no effect |

**What are `scene` and `arm`?** `simulate<robots::arm6::View>()` gives both. `scene` is the simulated world: it owns the robot and makes the time pass. A real robot has no scene. `arm` is a `View`, the robot by the names of its parts. Lesson 04 compares the ways to open a robot, and says which one a real robot uses.

**Where does the name come from?** The [arm description](robots/worlds/arm6.world.yaml) gives `joint2` the alias `shoulder`. During the build, `robotik-gen` writes the class `View` from this file, in `build/linux-gcc-debug/gen/generated/robots/Arm6.hpp`. Both routes below give you an `Axis<Radians>`. Keep it and use the same commands in the loop.

| When do you know the robot? | Get the axis | What can go wrong? |
|---|---|---|
| At build time, as in 02 | `arm.shoulder()` from the view | A typo fails to compile. Opening the scene can still fail. |
| At startup, as in 03 | `axis<Radians>(joints, "joint2")` for the same shoulder | Check the result once before moving. A missing name or a sliding joint fails here. |

**What does your controller know?** If you just know where to go, start with `moveTo`. Lesson 03 tries them on the base of the arm.

| You supply | Command | Example |
|---|---|---|
| A destination | `moveTo(position)` | Raise the shoulder to 0.3 rad, at half of the largest speed of the joint |
| A destination and a speed | `moveTo(position, speed)` | The same, slowly |
| A position and speed at each step | `follow(position, speed)` | Follow a path computed by your program |
| A speed | `spin(speed)` | Turn a wheel |
| A torque or force | `push(effort)` | Apply the effort computed by your controller |

[Try the same controller with both setups](../guides/command-a-joint.md). For several joints, see [when to use a posture or an array](../guides/command-a-joint.md#-decide-which-joints-to-change).

## 🦾 2. Move the arm

Compare **05 and 06**. First predict where the tool would be, then find angles that put it there. Neither calculation moves the arm. Lesson 06 then goes there. In **07 and 08**, watch the path between the endpoints. [Joint and linear moves](../concepts/06-joint-and-linear-moves.md) explains why two paths to the same point differ.

| Source | Suffix | What to look for |
|---|---|---|
| [05 ForwardKinematics](05-ForwardKinematics.cpp) | `fk` | A joint that turns moves the tool on a circle and turns it. A [gantry](robots/worlds/gantry.world.yaml) slide moves it in a line |
| [06 InverseKinematics](06-InverseKinematics.cpp) | `ik` | The calculation is right within 1 mm. The measured error is the one of the motors |
| [07 FollowTrajectory](07-FollowTrajectory.cpp) | `trajectory` | How [two sets of limits and gains](../guides/measure-arm-moves.md#-compare-two-moves) change the same motion |
| [08 MoveStraight](08-MoveStraight.cpp) | `straight` | MoveL stays within 10 mm of the line. Compare the MoveJ error |

## 🏭 3. Build a world and sense it

In **09**, compare the C++ and YAML descriptions of the same world. In **10**, two sensors see the same movement and must agree. In **11 and 12**, the robot uses its sensors to act: a lidar stops the base, and a camera finds an object.

| Source | Suffix | What to look for |
|---|---|---|
| [09 DropCube](09-DropCube.cpp) | `cell` | After 3 s the cube rests on the floor in both worlds |
| [10 ReadSensor](10-ReadSensor.cpp) | `sensor` | The IMU lags by 20 ms. Its angle agrees with the encoder within 0.01 rad |
| [11 DriveBase](11-DriveBase.cpp) | `base` | The base stops within 1 m of the wall with less than 2 cm of odometry error |
| [12 FindWithCamera](12-FindWithCamera.cpp) | `camera` | Blue pixels locate the cube within 2 cm |

## 🧩 4. Write skills

Compare **02 and 13**. In 02 you choose how long to run. In 13 a [skill](../concepts/07-skills-and-behavior-trees.md) reserves the arm and reports when it finishes. In both, read the encoder to check the result.

For the difference between a robot, a cell and a mission, see [Four small programs](../tutorials/02-four-small-programs.md).

| Source | Suffix | What to look for |
|---|---|---|
| [13 RunSkill](13-RunSkill.cpp) | `skill` | Raise the shoulder to 0.5 rad with a 10 s deadline |
| [14 WriteSkill](14-WriteSkill.cpp) | `write-skill` | The [Wave skill](Wave.hpp) finishes near −0.5 rad on both runs |
| [15 TwoRobots](15-TwoRobots.cpp) | `two-robots` | In [one cell](robots/worlds/two_arms.world.yaml), the right arm mirrors the left and stops when the left fails |
| [16 RecoverFromFault](16-RecoverFromFault.cpp) | `fault` | [Recover from a fault](../guides/recover-from-a-fault.md) and request the skill again |

## 🎬 5. Chain the skills

In **17**, a behavior tree calls the skill of lesson 14. In **18**, a scenario file names the world and the conditions of success, and the program gives its path. Lesson 18 checks the result without a window. Lesson 19 opens the same scenario in a window and needs a display.

| Source | Suffix | What to look for |
|---|---|---|
| [17 BehaviorTree](17-BehaviorTree.cpp) | `tree` | A sequence calls Home, Wave, then Home |
| [18 RunScenario](18-RunScenario.cpp) | `scenario` | The [HelloWorld scenario](../tutorials/HelloWorld/scenarios/hello.scenario.yaml) reports `PASS` |
| [19 ViewScenario](19-ViewScenario.cpp) | `view` | The same scenario, in a window |

Lessons 18 and 19 need the HelloWorld plugin and the path of the scenario:

```bash
make robotik_hello_world robotik-example-scenario robotik-example-view
build=build/linux-gcc-debug
hello="$build/lib/robotik/plugins/HelloWorld/scenarios/hello.scenario.yaml"
"$build/bin/robotik-example-scenario" "$hello"
"$build/bin/robotik-example-view" "$hello"
```

## 🧠 6. Plan from a goal

In step 5 you wrote the sequence. Here you give a goal, and the planner finds the sequence.

Compare **20 and 21**. In 20 the robot has moved while the planner was working. In 21 the planner never knew where the pear belonged. Replanning helps in the first case. In the second, someone must supply the missing fact.

| Source | Suffix | What to look for |
|---|---|---|
| [20 PlanAndReplan](20-PlanAndReplan.cpp) | `replan` | [The robot rejects an outdated plan](../concepts/08-pddl-planner.md#-a-change-of-starting-point) |
| [21 LearnFact](21-LearnFact.cpp) | `learn` | [Why the pear needs a second attempt](../tutorials/13-a-robot-that-reasons.md#-the-same-robot-without-a-plugin) |
| [22 AskHuman](22-AskHuman.cpp) | `ask` | Add `--interactive` and answer `blue_cube` to change the choice without a server |

## 🎓 7. Score a policy

In **23**, the policy is already written. RobotIK supplies observations, accepts actions and scores each run. Try the [pick and place demo](../case-studies/pick-and-place-rl.md) to compare parallel runs and replay their results.

| Source | Suffix | What to look for |
|---|---|---|
| [23 LearningEnvironment](23-LearningEnvironment.cpp) | `learning` | The same policy earns the same score twice and beats random actions |

## 🔌 8. Prepare a real robot

These programs use software drivers. No physical robot is required. The [driver code](common) is separate from the lessons.

Compare **02 and 24** to see how a driver affects the measurement. Then run **25 and 29**. The first copies angles between two arms. In the second, someone moves the follower while the cable is out. Watch what happens on reconnection, after acknowledgement and on the first new command. See [how the driver handles feedback and recovery](../architecture/07-backends.md#-compare-the-software-drivers).

| Source | Suffix | What to look for |
|---|---|---|
| [24 CustomBackend](24-CustomBackend.cpp) | `backend` | An ideal servo reports the target in one cycle |
| [25 Teleoperate](25-Teleoperate.cpp) | `teleop` | Two SO-101 arms match joint angles with different gears |
| [26 SameMission](26-SameMission.cpp) | `same-mission` | After reconnection the mission needs acknowledgement and a new request |
| [27 CompiledRobot](27-CompiledRobot.cpp) | `compiled-robot` | A [compiled model](../guides/compile-a-robot.md) drives four wheels |
| [28 CalibrateRobot](28-CalibrateRobot.cpp) | `calibrate` | A different machine fails the [calibration check](../guides/calibrate-a-robot.md) |
| [29 RecoverHardware](29-RecoverHardware.cpp) | `recover` | A different machine is refused. With the right one, the arms close a 1.2 rad gap gradually |
| [30 DegradedMode](30-DegradedMode.cpp) | `degraded` | Compare the greeting before and after a device fails |

## ✅ Check all the lessons without a window

`make check-examples` runs 29 lessons, all but 19. Run it from the repository root. If you set `PLUGINS`, include `HelloWorld`. Make stops at the first failure.

- Lessons 07, 10 and 12 print the paths of their output files. Pass a directory as the first argument to save them there.
- Lesson 12 needs OpenGL through EGL. For software rendering with Mesa, try `LIBGL_ALWAYS_SOFTWARE=1 make check-examples`.
- Lesson 21 reads the [Sorter files](../tutorials/Sorter). Keep the repository root as the working directory.
