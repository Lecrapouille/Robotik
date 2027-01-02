# 🧪 RobotIK in small C++ programs

[⏫ RobotIK](../README.md)

Start with [01-MoveJoint.cpp](01-MoveJoint.cpp). Each C++ program has its own `main`.
You can change a target, run one program and inspect its output without
opening a window or writing a plugin.

## 📋 The programs in reading order

The number of a file gives its place in the reading order. The name of the program has no number: `01-MoveJoint.cpp` builds `robotik-example-joint`. The library is the highest one that the program needs.

| File | Program | Library | What it does |
|---|---|---|---|
| [01-MoveJoint.cpp](01-MoveJoint.cpp) | `robotik-example-joint` | `robotik-simulation` | Command one joint and read its angle |
| [02-CommandJoints.cpp](02-CommandJoints.cpp) | `robotik-example-ways` | `robotik-simulation` | Command the joints in seven ways |
| [03-ForwardKinematics.cpp](03-ForwardKinematics.cpp) | `robotik-example-fk` | `robotik-simulation` | Predict where an arm and a Cartesian robot go |
| [04-InverseKinematics.cpp](04-InverseKinematics.cpp) | `robotik-example-ik` | `robotik-simulation` | Solve for a point and check the position error |
| [05-FollowTrajectory.cpp](05-FollowTrajectory.cpp) | `robotik-example-trajectory` | `robotik-simulation` | Tune a trajectory and record it in a CSV file |
| [06-ReadSensor.cpp](06-ReadSensor.cpp) | `robotik-example-sensor` | `robotik-simulation` | Compare an IMU with the encoder of a joint |
| [07-MoveStraight.cpp](07-MoveStraight.cpp) | `robotik-example-straight` | `robotik-simulation` | Move the tool along a straight line |
| [08-DropCube.cpp](08-DropCube.cpp) | `robotik-example-cell` | `robotik-simulation` | Describe a world in C++ then in YAML |
| [09-DriveBase.cpp](09-DriveBase.cpp) | `robotik-example-base` | `robotik-simulation` | Drive a mobile base to a wall with a lidar |
| [10-FindWithCamera.cpp](10-FindWithCamera.cpp) | `robotik-example-camera` | `robotik-viewer` | Find a cube in the picture of a camera |
| [11-RunSkill.cpp](11-RunSkill.cpp) | `robotik-example-skill` | `robotik-simulation` | Run a single skill with a deadline |
| [12-WriteSkill.cpp](12-WriteSkill.cpp) | `robotik-example-write-skill` | `robotik-simulation` | Register and reuse a custom skill |
| [13-TwoRobots.cpp](13-TwoRobots.cpp) | `robotik-example-two-robots` | `robotik-simulation` | Move two arms together in one cell |
| [14-RecoverFromFault.cpp](14-RecoverFromFault.cpp) | `robotik-example-fault` | `robotik-simulation` | Break the arm during a skill then repair it |
| [15-BehaviorTree.cpp](15-BehaviorTree.cpp) | `robotik-example-tree` | `robotik-simulation` | Call a custom skill from a sequence |
| [16-RunScenario.cpp](16-RunScenario.cpp) | `robotik-example-scenario` | `robotik-simulation` | Check the verdict of a packaged scenario |
| [17-PlanAndReplan.cpp](17-PlanAndReplan.cpp) | `robotik-example-replan` | `robotik-autonomy` | Replace a plan with a stale departure point |
| [18-LearnFact.cpp](18-LearnFact.cpp) | `robotik-example-learn` | `robotik-simulation` | Teach the sorter a fact and retry a goal |
| [19-AskHuman.cpp](19-AskHuman.cpp) | `robotik-example-ask` | `robotik-autonomy` | Resolve an ambiguous request |
| [20-LearningEnvironment.cpp](20-LearningEnvironment.cpp) | `robotik-example-learning` | `robotik-simulation` | Make an environment for reinforcement learning |
| [21-CustomBackend.cpp](21-CustomBackend.cpp) | `robotik-example-backend` | `robotik-runtime` | Test a driver without a simulator |
| [22-Teleoperate.cpp](22-Teleoperate.cpp) | `robotik-example-teleop` | `robotik-runtime` | Copy an arm moved by hand with other gears |
| [23-SameMission.cpp](23-SameMission.cpp) | `robotik-example-same-mission` | `robotik-simulation` | Run one mission in the simulator then on a driver |
| [24-CompiledRobot.cpp](24-CompiledRobot.cpp) | `robotik-example-compiled-robot` | `robotik-runtime` | Set up a mobile base from generated C++, without YAML |
| [25-CalibrateRobot.cpp](25-CalibrateRobot.cpp) | `robotik-example-calibrate` | `robotik-runtime` | Measure the errors of the encoders and start safely |
| [26-RecoverHardware.cpp](26-RecoverHardware.cpp) | `robotik-example-recover` | `robotik-runtime` | Exchange two arms, unplug one, then work again |
| [27-DegradedMode.cpp](27-DegradedMode.cpp) | `robotik-example-degraded` | `robotik-autonomy` | Welcome a person without a voice, an eye or an arm |
| [28-ViewScenario.cpp](28-ViewScenario.cpp) | `robotik-example-view` | `robotik-viewer` | Show a scenario of a plugin in a window |

The comments of each program explain it step by step, in the order of the code. The types are written in full, without `auto`, so that you can find each class in the [API reference](../doc/reference/api/README.md).

Programs 1 to 27 are lessons: each one checks its own result and needs no window. It returns `EXIT_SUCCESS` when the result is right, and `EXIT_FAILURE` with a message or the wrong value when it is not. Program 28 opens a window.

You do not need all of them. To drive motors, read lessons 1 to 7, then 21 to 26. To write the behavior of a robot, read lessons 1 and 8, then 11 to 19 and 27.

Three files have no number because they are not programs. [Lesson.hpp](Lesson.hpp) calls the function of a lesson and prints why it failed. [Wave.hpp](Wave.hpp) is the skill shared by lessons 12 and 15. [walk.domain.pddl](walk.domain.pddl) is the planning domain of lesson 17.

The folder [common](common) has the machines that lessons 22, 26 and 27 invent: servomotors, a bus with its cable, a camera that freezes. Read the lesson first, then these files when you write your own driver.

## 🏷 Where `arm.shoulder()` comes from

The folder [robots](robots) describes the robots of the lessons. During the build, `robotik-gen` reads these files and writes a C++ class for each robot, with a method for each joint, each device and each link. A wrong name or a wrong unit does not compile. Open `build/linux-gcc-debug/gen/robots/Arm6.hpp` to read one.

| World file | Header | Lessons |
|---|---|---|
| [arm6](robots/worlds/arm6.world.yaml) | `robots/Arm6.hpp` | 1 to 8, 11, 13, 14, 21, 23, 25 |
| [gantry](robots/worlds/gantry.world.yaml) | `robots/Gantry.hpp` | 3 |
| [rover](robots/worlds/rover.world.yaml) | `robots/Rover.hpp` | 9 |
| [table](robots/worlds/table.world.yaml) | `robots/SeeingArm.hpp` | 10 |
| [so101](robots/worlds/so101.world.yaml) | `robots/Leader.hpp`, `robots/Follower.hpp` | 22, 26 |
| [greeter](robots/worlds/greeter.world.yaml) | `robots/Greeter.hpp` | 27 |

Lessons 12, 15 and 20 find their joint with its name as a text, one time, before the movement. Use this way for code that must work with robots that you do not know when you compile. To do the same for your robot, read [Compile a robot](../doc/guides/compile-a-robot.md).

## 🗺 What RobotIK can do, and where to see it

A lesson shows one idea in one file. For the domains that need more code or data, the demo is the example.

| Domain | Lessons | Demo or page |
|---|---|---|
| Joints and motors | 1, 2, 5 | [Size the motors of an arm](../doc/guides/size-arm-motors.md) |
| Kinematics | 3, 4 | [Tools and frames](../doc/concepts/03-tools-and-frames.md) |
| Trajectories: limits, gains, straight lines | 5, 7 | [Painter](../doc/case-studies/painter.md) |
| Sensors: IMU, lidar, camera | 6, 9, 10 | [Simulated and real sensors](../doc/concepts/12-simulated-and-real-sensors.md) |
| Physics and objects | 8 | [Pick and place](../doc/case-studies/pick-and-place.md) |
| Mobile bases | 9 | [Holonomic grid](../doc/case-studies/holonomic-grid.md), [line follower](../doc/case-studies/line-follower.md) |
| Several robots | 13, 22 | [Dual arm](../doc/case-studies/dual-arm.md) |
| Skills and faults | 11, 12, 14, 27 | [Recover from a fault](../doc/guides/recover-from-a-fault.md) |
| Behavior trees and scenarios | 15, 16 | [Hello world](../doc/case-studies/hello-world.md) |
| Planning with PDDL | 17, 18 | [Tidy room](../doc/case-studies/tidy-room.md) |
| Dialogue with a person | 19 | [Talking to the robot](../doc/concepts/09-talking-to-the-robot.md) |
| Reinforcement learning | 20 | [Pick and place with a learned policy](../doc/case-studies/pick-and-place-rl.md) |
| Real hardware | 21, 22, 23, 24, 25, 26 | [Compile a robot](../doc/guides/compile-a-robot.md), [calibrate a robot](../doc/guides/calibrate-a-robot.md) |
| 3D view | 10, 28 | [Show a simulation in a window](../doc/guides/show-a-simulation-in-a-window.md) |
| Walking robots | — | [Humanoid](../doc/case-studies/humanoid-walk.md), [MicroDuck](../doc/case-studies/micro-duck.md) |
| People around the robot | — | [Reception](../doc/case-studies/reception.md) |
| Factories: several cells on one clock | — | [Cells and factories](../doc/concepts/11-cells-and-factories.md) |

## 🚀 Start an application

For a single simulated robot, these statements are the working part of
[11-RunSkill.cpp](11-RunSkill.cpp). The simulation owns the cell and the mission.

```cpp
using namespace robotik::literals;
std::unique_ptr<robotik::Simulation> simulation =
    robotik::require(robotik::Simulation::openRobot(
        "robotik.robots.generic.arm6.arm_6axis"));
robotik::SkillId const raise = simulation->mission().skills().add<robotik::MoveJointSkill>(
    { .name = "Raise" }, "joint2", 0.5_rad);
robotik::SkillState const result = robotik::run(*simulation, raise, 10.0_s);
```

`openRobot` takes a robot of an asset pack (`arm_6axis`: a home posture
and an actuator named `arm`) or a model alone (`robot_6axis`: its joints
become one group). Both can be stopped, and two skills never move the same
joint together. `MoveJointSkill` reserves the arm by itself. A skill that
you write says it in `needs`, or you give `.resources` when you add it.

To put objects beside the robot, write the world as a text, as
[08-DropCube.cpp](08-DropCube.cpp) does, and give it to `Simulation::openWorld`:

```cpp
robotik::CellDesc cell = robotik::require(robotik::parseWorld(R"(
entities:
  - { id: arm, use: robotik.robots.generic.arm6.arm_6axis }
  - id: cube
    type: prop
    shape: { type: box, size: [0.04, 0.04, 0.04] }
    pose: { position: [0.4, 0.2, 0.02] }
)"));
std::unique_ptr<robotik::Simulation> simulation =
    robotik::require(robotik::Simulation::openWorld(std::move(cell)));
```

Use [openWorld](18-LearnFact.cpp) for an existing world file. These shortcuts
use the standard asset packs. For a custom resolver, call `readWorld` or `loadWorld`.

[PlanAndReplan](17-PlanAndReplan.cpp) uses `Mission` directly. An empty cell
provides a clock for symbolic actions without loading a simulated robot.
Use `instantAction` for an operation that is done when the call returns: write
a fact, light a lamp. Return a `Result<void>` to say why it failed. A gripper
needs a measure to know that it is closed: write a skill. For motion that needs feedback, see the `tick` and `cancel` methods in
[Wave.hpp](Wave.hpp).

## ▶ Run the 27 lessons

From the repository root, after the [Linux build setup](../doc/tutorials/01-getting-started.md),
run the following command. Include HelloWorld if you set `PLUGINS` yourself.

```bash
make check-examples
```

This builds all 27 programs and the HelloWorld package. Make stops at
the first nonzero exit code. For a Linux GCC debug build you can also run
each program separately.

```bash
build=build/linux-gcc-debug
bin="$build/bin"
hello="$build/lib/robotik/plugins/HelloWorld/scenarios/hello.scenario.yaml"

"$bin/robotik-example-joint"
"$bin/robotik-example-ways"
"$bin/robotik-example-fk"
"$bin/robotik-example-ik"
"$bin/robotik-example-trajectory"
"$bin/robotik-example-sensor"
"$bin/robotik-example-straight"
"$bin/robotik-example-cell"
"$bin/robotik-example-base"
"$bin/robotik-example-camera"
"$bin/robotik-example-skill"
"$bin/robotik-example-write-skill"
"$bin/robotik-example-two-robots"
"$bin/robotik-example-fault"
"$bin/robotik-example-tree"
"$bin/robotik-example-scenario" "$hello"
"$bin/robotik-example-replan"
"$bin/robotik-example-learn"
"$bin/robotik-example-ask"
"$bin/robotik-example-learning"
"$bin/robotik-example-backend"
"$bin/robotik-example-teleop"
"$bin/robotik-example-same-mission"
"$bin/robotik-example-compiled-robot"
"$bin/robotik-example-calibrate"
"$bin/robotik-example-recover"
"$bin/robotik-example-degraded"
```

Run the programs from the repository root, because some of them read files with a relative path.
Lesson 16 opens the HelloWorld plugin that you built. Lesson 18 reads the files of the Sorter tutorial.

Lesson 10 draws a picture with OpenGL, without a window (EGL). On a computer without a graphics card, add `LIBGL_ALWAYS_SOFTWARE=1` before the command.

Lessons 5, 6 and 10 write their records (CSV) or their picture (PPM) in the temporary folder of the system and print the path. To choose another folder, give it as argument:

```bash
"$bin/robotik-example-trajectory" .
```

All times below are simulated.

## 🦾 From a target to a measurement

These lessons use one robot, without a skill. A joint that turns has a `Revolute` handle and takes radians. A joint that slides has a `Prismatic` handle and takes metres. The compiler refuses the other unit.

A program finds its joints once, before the movement: `view` does it. The loop then uses the joints found. A search at each step costs little for one arm, but a wrong name would stop the robot in the middle of its work.

| Program | Question | Observable result |
|---|---|---|
| 1. [MoveJoint](01-MoveJoint.cpp) | Did the joint reach its target? | The measured angle is within 0.02 rad of 0.3 rad. |
| 2. [CommandJoints](02-CommandJoints.cpp) | Which ways are there to command a joint? | Each measured angle is within 0.02 rad of its target. A speed and a torque move the joint too. |
| 3. [ForwardKinematics](03-ForwardKinematics.cpp) | Where would the tool be? The same question for an arm and for a Cartesian robot. | One joint of the arm moves the tool on a circle. Each joint of the Cartesian robot moves it along one axis. |
| 4. [InverseKinematics](04-InverseKinematics.cpp) | Can we recover angles for that point? | Forward kinematics checks the solution to within 1 mm. |
| 5. [FollowTrajectory](05-FollowTrajectory.cpp) | What do the limits and the gains change? | Higher limits give a shorter movement and a larger acceleration. |
| 6. [ReadSensor](06-ReadSensor.cpp) | Do the IMU and the encoder measure the same movement? | The two angles differ by less than 0.01 rad. The first value is 20 ms old. |
| 7. [MoveStraight](07-MoveStraight.cpp) | Does the tool stay on the line? | The linear move stays within 10 mm. The joint move goes at least two times farther. |

Lesson 2 shows the seven ways to command the joints, from the most common to the most direct:

| Way | Call | Use it for |
|---|---|---|
| 1 | `runtime().hold(posture)` | The posture at the start of a simulation. The arm is there at once. |
| 2 | `arm.shoulder().moveTo(0.3_rad)` | One joint. The compiler checks the unit. |
| 3 | `moveTo(id, value)` | A loop over the joints. The value has no unit. |
| 4 | `moveTo(values)` | All the joints, for example a solution of lesson 4. |
| 5 | `follow(handle, angle, speed)` | A path that your program computes at each step. |
| 6 | `spin(handle, speed)` | A wheel. |
| 7 | `push(handle, torque)` | A controller that computes torques. |

A trajectory (lesson 5) and a skill (lesson 11) call these functions for you.

Lesson 5 plays the same trajectory with soft settings, then with quick ones. Open the two CSV files in a spreadsheet and draw the column `acceleration_rad_s2`. Then change one value at a time:

| Setting | A higher value | Too high |
|---|---|---|
| `acceleration` | A shorter movement | The motor reaches its largest torque and is late. |
| `jerk` | A quicker start | The arm shakes at the start and at the end. |
| `kp` | A smaller error | The joint vibrates around the reference. |
| `kd` | Fewer vibrations | The joint is slow and noisy. |

In lesson 4 the seed is the solver's starting guess. Try changing it while
keeping the target fixed. Several joint configurations can put the tool at
the same point because this task leaves the orientation free.

## 🔎 Who controls the next step?

| Program | Your code supplies | What to check |
|---|---|---|
| 8. [DropCube](08-DropCube.cpp) | The same world two times, in C++ and in YAML | In both, the cube is on the floor after 3 s and the arm has moved. |
| 9. [DriveBase](09-DriveBase.cpp) | The velocity of the base until the lidar sees the wall | The base stops at less than 1 m from the wall. The odometry error is below 2 cm. |
| 10. [FindWithCamera](10-FindWithCamera.cpp) | A detector of blue pixels | The calculated position of the cube is within 2 cm of the true one. |
| 11. [RunSkill](11-RunSkill.cpp) | A named skill and a 10 s deadline | The skill succeeds and the joint reaches 0.5 rad. |

Compare lessons 1 and 11. In lesson 1, your program chooses how
long to drive the joint. In lesson 11, `robotik::run` steps the skill and
returns when it ends or the deadline expires. Both programs read the
measured angle separately.

## 🧩 From a skill to a scenario

| Program | What decides the next action? | Observable result |
|---|---|---|
| 12. [WriteSkill](12-WriteSkill.cpp) | [Wave](Wave.hpp) changes direction when the joint reaches its target. | Two runs of the same skill finish near −0.5 rad. |
| 13. [TwoRobots](13-TwoRobots.cpp) | Two skills run together, one for each arm. Then the right arm reads the left one and copies it. At the end the left arm breaks, and the right one stops too. | The two angles are opposite and the arms do not touch. |
| 14. [RecoverFromFault](14-RecoverFromFault.cpp) | The scheduler stops the skill when the arm fails. Your code starts it again after the repair. | The run fails with a reason, then the next one succeeds. |
| 15. [BehaviorTree](15-BehaviorTree.cpp) | The [HelloWorld sequence](../doc/tutorials/HelloWorld/scenarios/skills.bt.yaml) chooses Home, Wave, Home. | The tree succeeds and Wave actually ran. |
| 16. [RunScenario](16-RunScenario.cpp) | The scenario file of a plugin. Your code gives its path. | HelloWorld prints `PASS` after about 2 s. The example stops any run at 60 s. |

## 🧭 From a goal to a plan

| Program | What decides the next action? | Observable result |
|---|---|---|
| 17. [PlanAndReplan](17-PlanAndReplan.cpp) | Kairos plans with the [walk domain](walk.domain.pddl) and the executor checks the latest observation. | The accepted action is `(go c b)` after the start changes from a to c. |
| 18. [LearnFact](18-LearnFact.cpp) | The planner sorts the fruit with the facts that it knows. | The first attempt on the pear fails. After the retry the pear is inside the fruit box. |
| 19. [AskHuman](19-AskHuman.cpp) | Conversation asks for a missing object and checks the reply. | The tool call names the chosen cube. |

Lesson 17 uses a simulated search latency of 100 ms. Its navigation skill
only updates a string. Try removing the assignment to `"c"` and rebuilding
with `make robotik-example-replan`. The action should become `(go a b)`.
The check then fails even though the destination is correct. Restore the
assignment to test the stale plan again.

Lesson 19 uses a scripted language model and stops before dispatching the
tool. No server or credentials are needed. The default reply is `red_cube`.
To choose the other cube, run the command below and type `blue_cube`.

```bash
"$bin/robotik-example-ask" --interactive
```

## 🧠 Why does the first pear attempt fail in lesson 18?

The [world](../doc/tutorials/Sorter/worlds/table.world.yaml) gives the
positions of the fruit and boxes. The [domain](../doc/tutorials/Sorter/scenarios/sorter.domain.pddl)
defines `sorted` with two conditions. The object must be inside a box and
it must belong in that box. Seeing the pear only supplies its location.

1. The initial facts tell the arm where the apple belongs. It sorts the apple.
2. The planner lacks a destination for the pear. The program prints the error.
3. `mission.learn` adds the destination supplied by the operator. The arm
   retries the same goal. The program checks the simulated position independently.

Try adding `(belongs pear fruit_box)` to the initial facts alongside the
apple fact. Rebuild with `make robotik-example-learn`. The first attempt
should now succeed. The program returns `EXIT_FAILURE` because that success contradicts
the experiment. Remove the extra fact and rebuild to restore the lesson.

This example supplies the fact in C++. [A robot that reasons](../doc/tutorials/13-a-robot-that-reasons.md)
extends the task with rules and dialogue.

## 🎓 From a simulation to a learned policy

20. [LearningEnvironment](20-LearningEnvironment.cpp) gives a simulation the three parts that a learning program needs: what the policy sees, what it does, and the reward. A simple policy reaches the goal, two times with the same score. Random actions have a lower score. RobotIK does not train the policy.

## 🔌 From commands to feedback

21. [CustomBackend](21-CustomBackend.cpp) connects an ideal servo to a robot
    cell using only `robotik-runtime`. A single cycle copies a 0.3 rad target
    into the measurement. Compare this with lesson 1, where the simulated
    motor takes time to respond. A real driver must read its own encoder.

22. [Teleoperate](22-Teleoperate.cpp) simulates the two arms of an SO-101, a leader moved by hand and a follower that copies it. Their gearboxes are different: the same hand turns the wrist of the leader several times farther than the one of the follower. The loop that copies the angles contains no ratio, because the gearbox belongs to the driver. The values of the motors are plausible, not measured.

23. [SameMission](23-SameMission.cpp) runs one mission two times: in the simulator, then on a virtual drive that behaves as a motor controller. The function that prepares the mission is the same. The program then unplugs the cable of the drive: the skill fails with a reason and frees the arm. When the cable is back, the arm stays still until a person acknowledges, then it waits for a new request. To use a real robot, replace the virtual drive by your driver.

24. [CompiledRobot](24-CompiledRobot.cpp) reads no file. `robotik-gen` wrote the model of the robot, its actuators and a class with a method for each joint and each actuator ([Compile a robot](../doc/guides/compile-a-robot.md)). The program prints four wheel speeds.

25. [CalibrateRobot](25-CalibrateRobot.cpp) measures the errors of the encoders of one machine and keeps them in a file. The next start uses the file: the arm knows its real position and does not move. With another machine, the start is refused before the motors have power.

26. [RecoverHardware](26-RecoverHardware.cpp) does the work of lesson 22 on a bad day: two calibrations exchanged, a cable unplugged, an arm moved by hand, another machine at the end of the cable. Each time, the motors get no target until a person has looked at the right machine. At the end the two arms are 1.2 rad apart, so the program does not copy at once: it brings them together at 0.3 rad/s first. It prints one line per check.

27. [DegradedMode](27-DegradedMode.cpp) welcomes people with a head, a voice and an arm. Each device can fail alone. Before each welcome, the program asks which devices work, and chooses its skills: a large gesture without the voice, other words without the arm, an invitation without the camera. After the repair the first choice is back.

## 🔧 A window

[28-ViewScenario.cpp](28-ViewScenario.cpp) attaches a viewer to the package used in lesson 16. Run `make robotik-example-view` then `"$bin/robotik-example-view" "$hello"` with a display.

See [Four small programs](../doc/tutorials/02-four-small-programs.md) for
the layer boundaries and [Your first plugin](../doc/tutorials/04-your-first-plugin.md)
to turn a program into a reusable scenario.
