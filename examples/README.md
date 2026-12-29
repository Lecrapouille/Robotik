# 🧪 RobotIK in small C++ programs

[⏫ RobotIK](../README.md)

Start with [MoveJoint.cpp](MoveJoint.cpp). Each C++ program has its own `main`.
You can change a target, run one program and inspect its output without
opening a window or writing a plugin.

## Start an application

For a single simulated robot, these statements are the working part of
[RunSkill.cpp](RunSkill.cpp). Keep the world alive while using its mission.

```cpp
using namespace robotik::literals;
auto world = robotik::require(robotik::StandaloneMission::openRobot(
    "robotik.robots.generic.arm6.arm_6axis"));
auto& mission = world.mission();
auto raise = mission.skills().add<robotik::MoveJointSkill>(
    { .name = "Raise" }, "joint2", 0.5_rad);
auto result = mission.run(raise, 10.0_s);
```

`openRobot` takes a robot of an asset pack (`arm_6axis`: a home posture
and an actuator named `arm`) or a model alone (`robot_6axis`: its joints
become one group). Both can be stopped, and two skills never move the same
joint together. `MoveJointSkill` reserves the arm by itself. A skill that
you write says it in `getNeeds`, or you give `.resources` when you add it.

To put objects beside the robot, write the world as a text, as
[DropCube.cpp](DropCube.cpp) does, and give it to `StandaloneMission::open`:

```cpp
auto cell = robotik::require(robotik::parseWorld(R"(
entities:
  - { id: arm, use: robotik.robots.generic.arm6.arm_6axis }
  - id: cube
    type: prop
    shape: { type: box, size: [0.04, 0.04, 0.04] }
    pose: { position: [0.4, 0.2, 0.02] }
)"));
auto world = robotik::require(robotik::StandaloneMission::open(std::move(cell)));
```

Use [openWorld](LearnFact.cpp) for an existing world file. These shortcuts
use the standard asset packs. For a custom resolver, call `readWorld` or `loadWorld`.

[PlanAndReplan](PlanAndReplan.cpp) uses `Mission` directly. An empty team
provides a clock for symbolic actions without loading a simulated robot.
Use `instantAction` for an operation that is done when the call returns: write
a fact, light a lamp. Return a `Result<void>` to say why it failed. A gripper
needs a measure to know that it is closed: write a skill. For motion that needs feedback, see the `tick` and `cancel` methods in
[Wave.hpp](Wave.hpp).

## ▶ Run the 14 lessons

From the repository root, after the [Linux build setup](../doc/tutorials/01-getting-started.md),
run the following command. Include HelloWorld if you set `PLUGINS` yourself.

```bash
make check-examples
```

This builds all 14 programs and the HelloWorld package. Make stops at
the first nonzero exit code. For a Linux GCC debug build you can also run
each program separately.

```bash
build=build/linux-gcc-debug
bin="$build/bin"
hello="$build/lib/robotik/plugins/HelloWorld/scenarios/hello.scenario.yaml"

"$bin/robotik-example-joint"
"$bin/robotik-example-cell"
"$bin/robotik-example-skill"
"$bin/robotik-example-scenario" "$hello"
"$bin/robotik-example-learn"
"$bin/robotik-example-fk"
"$bin/robotik-example-ik"
"$bin/robotik-example-trajectory"
"$bin/robotik-example-sensor"
"$bin/robotik-example-write-skill"
"$bin/robotik-example-tree"
"$bin/robotik-example-replan"
"$bin/robotik-example-ask"
"$bin/robotik-example-backend"
```

The first three programs use the six-axis arm in the standard asset packs.
The fourth opens a built plugin. The fifth reads the Sorter tutorial files
relative to the repository root. Run the remaining examples from the same directory. All times below are simulated.

## 🔎 Who controls the next step?

| Program | Your code supplies | What to check |
|---|---|---|
| 1. [MoveJoint](MoveJoint.cpp) | A target and 4 s of simulated time | The measured angle is within 0.02 rad of 0.3 rad. |
| 2. [DropCube](DropCube.cpp) | A free cube, a floor and one clock for both bodies | After 3 s the cube centre is below 0.1 m and the arm has moved. |
| 3. [RunSkill](RunSkill.cpp) | A named skill and a 10 s deadline | The skill succeeds and the joint reaches 0.5 rad. |
| 4. [RunScenario](RunScenario.cpp) | A path to a packaged scenario | HelloWorld prints `PASS` after about 2 s. The example stops any run at 60 s. |
| 5. [LearnFact](LearnFact.cpp) | A goal, a missing fact and the same goal again | The first attempt on the pear fails. After the retry the pear is inside the fruit box. |

Compare the first and third programs. In the first, your program chooses how
long to drive the joint. In the third, `mission.run` steps the skill and
returns when it ends or the deadline expires. Both programs read the
measured angle separately.

## 🧠 Why does the first pear attempt fail?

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
should now succeed. The program returns 2 because that success contradicts
the experiment. Remove the extra fact and rebuild to restore the lesson.

This example supplies the fact in C++. [A robot that reasons](../doc/tutorials/13-a-robot-that-reasons.md)
extends the task with rules and dialogue.

## 🦾 From a target to a measurement

| Program | Question | Observable result |
|---|---|---|
| 6. [ForwardKinematics](ForwardKinematics.cpp) | Where would the tool be at 0.3 rad? | The predicted point changes while the measured pose stays fixed. |
| 7. [InverseKinematics](InverseKinematics.cpp) | Can we recover angles for that point? | Forward kinematics checks the solution to within 1 mm. |
| 8. [FollowTrajectory](FollowTrajectory.cpp) | Did the arm visit both waypoints? | The measured angle rises above 0.25 rad before settling near 0.1 rad. |
| 9. [ReadSensor](ReadSensor.cpp) | Is a valid IMU sample fresh enough? | The first sample arrives at 30 ms, already 20 ms old. |

In lesson 7 the seed is the solver's starting guess. Try changing it while
keeping the target fixed. Several joint configurations can put the tool at
the same point because this task leaves the orientation free.

## 🧩 From a skill to a decision

| Program | What decides the next action? | Observable result |
|---|---|---|
| 10. [WriteSkill](WriteSkill.cpp) | [Wave](Wave.hpp) changes direction when the joint reaches its target. | Two runs of the same skill finish near −0.5 rad. |
| 11. [BehaviorTree](BehaviorTree.cpp) | The [HelloWorld sequence](../doc/tutorials/HelloWorld/scenarios/skills.bt.yaml) chooses Home, Wave, Home. | The tree succeeds and Wave actually ran. |
| 12. [PlanAndReplan](PlanAndReplan.cpp) | Kairos plans with the [walk domain](walk.domain.pddl) and the executor checks the latest observation. | The accepted action is `(go c b)` after the start changes from a to c. |
| 13. [AskHuman](AskHuman.cpp) | Conversation asks for a missing object and checks the reply. | The tool call names the chosen cube. |

Lesson 12 uses a simulated search latency of 100 ms. Its navigation skill
only updates a string. Try removing the assignment to `"c"` and rebuilding
with `make robotik-example-replan`. The action should become `(go a b)`.
The check then fails even though the destination is correct. Restore the
assignment to test the stale plan again.

Lesson 13 uses a scripted language model and stops before dispatching the
tool. No server or credentials are needed. The default reply is `red_cube`.
To choose the other cube, run the command below and type `blue_cube`.

```bash
"$bin/robotik-example-ask" --interactive
```

## 🔌 From commands to feedback

14. [CustomBackend](CustomBackend.cpp) connects an ideal servo to a robot
    team using only `robotik-runtime`. A single cycle copies a 0.3 rad target
    into the measurement. Compare this with lesson 1, where the simulated
    motor takes time to respond. A real driver must read its own encoder.

## 🔧 Two other entry points

- [CompiledRobot.cpp](CompiledRobot.cpp) uses a generated robot description
  and a driver with no motors. Run `make robotik-example-compiled-robot`
  then `"$bin/robotik-example-compiled-robot"` to print four wheel speeds.
- [ViewScenario.cpp](ViewScenario.cpp) attaches a viewer to the same package
  used in lesson 4. Run `make robotik-example-view` then
  `"$bin/robotik-example-view" "$hello"` with a display.

See [Four small programs](../doc/tutorials/02-four-small-programs.md) for
the layer boundaries and [Your first plugin](../doc/tutorials/04-your-first-plugin.md)
to turn a program into a reusable scenario.
