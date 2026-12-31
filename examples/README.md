# 🧪 RobotIK in small C++ programs

[⏫ RobotIK](../README.md)

Start with [01-MoveJoint.cpp](01-MoveJoint.cpp). Each C++ program has its own `main`.
You can change a target, run one program and inspect its output without
opening a window or writing a plugin.

## 📋 The programs in reading order

The number of a file gives its place in the reading order. The name of the program has no number: `01-MoveJoint.cpp` builds `robotik-example-joint`. The library is the highest one that the program needs.

| File | Program | Library | What it does |
|---|---|---|---|
| [01-MoveJoint.cpp](01-MoveJoint.cpp) | `robotik-example-joint` | `robotik-simulation` | Command the joints in seven ways and check what they measure |
| [02-ForwardKinematics.cpp](02-ForwardKinematics.cpp) | `robotik-example-fk` | `robotik-simulation` | Predict the tool position without moving |
| [03-InverseKinematics.cpp](03-InverseKinematics.cpp) | `robotik-example-ik` | `robotik-simulation` | Solve for a point and check the position error |
| [04-FollowTrajectory.cpp](04-FollowTrajectory.cpp) | `robotik-example-trajectory` | `robotik-simulation` | Follow two waypoints |
| [05-ReadSensor.cpp](05-ReadSensor.cpp) | `robotik-example-sensor` | `robotik-simulation` | Measure the age of an IMU sample |
| [06-DropCube.cpp](06-DropCube.cpp) | `robotik-example-cell` | `robotik-simulation` | Drop a cube while the arm moves in a shared world |
| [07-RunSkill.cpp](07-RunSkill.cpp) | `robotik-example-skill` | `robotik-simulation` | Run a single skill with a deadline |
| [08-WriteSkill.cpp](08-WriteSkill.cpp) | `robotik-example-write-skill` | `robotik-simulation` | Register and reuse a custom skill |
| [09-BehaviorTree.cpp](09-BehaviorTree.cpp) | `robotik-example-tree` | `robotik-simulation` | Call a custom skill from a sequence |
| [10-RunScenario.cpp](10-RunScenario.cpp) | `robotik-example-scenario` | `robotik-simulation` | Check the verdict of a packaged scenario |
| [11-PlanAndReplan.cpp](11-PlanAndReplan.cpp) | `robotik-example-replan` | `robotik-autonomy` | Replace a plan with a stale departure point |
| [12-LearnFact.cpp](12-LearnFact.cpp) | `robotik-example-learn` | `robotik-simulation` | Teach the sorter a fact and retry a goal |
| [13-AskHuman.cpp](13-AskHuman.cpp) | `robotik-example-ask` | `robotik-autonomy` | Resolve an ambiguous request |
| [14-CustomBackend.cpp](14-CustomBackend.cpp) | `robotik-example-backend` | `robotik-runtime` | Test a driver without a simulator |
| [15-CompiledRobot.cpp](15-CompiledRobot.cpp) | `robotik-example-compiled-robot` | `robotik-runtime` | Set up a mobile base from generated C++, without YAML |
| [16-ViewScenario.cpp](16-ViewScenario.cpp) | `robotik-example-view` | `robotik-viewer` | Show a scenario of a plugin in a window |

The comments of each program explain it step by step, in the order of the code. The types are written in full, without `auto`, so that you can find each class in the [API reference](../doc/reference/api/README.md).

Programs 1 to 14 are lessons: each one checks its own result and needs no window. Programs 15 and 16 are run on their own.

Two files have no number because they are not programs. [Wave.hpp](Wave.hpp) is the skill shared by lessons 8 and 9. [walk.domain.pddl](walk.domain.pddl) is the planning domain of lesson 11.

## 🚀 Start an application

For a single simulated robot, these statements are the working part of
[07-RunSkill.cpp](07-RunSkill.cpp). The simulation owns the cell and the mission.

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
[06-DropCube.cpp](06-DropCube.cpp) does, and give it to `Simulation::openWorld`:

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

Use [openWorld](12-LearnFact.cpp) for an existing world file. These shortcuts
use the standard asset packs. For a custom resolver, call `readWorld` or `loadWorld`.

[PlanAndReplan](11-PlanAndReplan.cpp) uses `Mission` directly. An empty cell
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
"$bin/robotik-example-fk"
"$bin/robotik-example-ik"
"$bin/robotik-example-trajectory"
"$bin/robotik-example-sensor"
"$bin/robotik-example-cell"
"$bin/robotik-example-skill"
"$bin/robotik-example-write-skill"
"$bin/robotik-example-tree"
"$bin/robotik-example-scenario" "$hello"
"$bin/robotik-example-replan"
"$bin/robotik-example-learn"
"$bin/robotik-example-ask"
"$bin/robotik-example-backend"
```

Run the programs from the repository root, because some of them read files with a relative path.
Lesson 10 opens the HelloWorld plugin that you built. Lesson 12 reads the files of the Sorter tutorial. All times below are simulated.

## 🦾 From a target to a measurement

These lessons use one arm, without a skill.

| Program | Question | Observable result |
|---|---|---|
| 1. [MoveJoint](01-MoveJoint.cpp) | Which ways are there to command a joint? | Each measured angle is within 0.02 rad of its target. A speed and a torque move the joint too. |
| 2. [ForwardKinematics](02-ForwardKinematics.cpp) | Where would the tool be at 0.3 rad? | The predicted point changes while the measured pose stays fixed. |
| 3. [InverseKinematics](03-InverseKinematics.cpp) | Can we recover angles for that point? | Forward kinematics checks the solution to within 1 mm. |
| 4. [FollowTrajectory](04-FollowTrajectory.cpp) | Did the arm visit both waypoints? | The measured angle rises above 0.25 rad before settling near 0.1 rad. |
| 5. [ReadSensor](05-ReadSensor.cpp) | Is a valid IMU sample fresh enough? | The first sample arrives at 30 ms, already 20 ms old. |

Lesson 1 shows the seven ways to command the joints, from the most common to the most direct:

| Way | Call | Use it for |
|---|---|---|
| 1 | `runtime().hold(posture)` | The posture at the start of a simulation. The arm is there at once. |
| 2 | `moveTo(handle, 0.3_rad)` | One joint. The compiler checks the unit. |
| 3 | `moveTo(id, 0.5)` | A loop over the joints. The value has no unit. |
| 4 | `moveTo(values)` | All the joints, for example a solution of lesson 3. |
| 5 | `follow(id, position, speed)` | A path that your program computes at each step. |
| 6 | `spin(handle, speed)` | A wheel. |
| 7 | `push(handle, torque)` | A controller that computes torques. |

A trajectory (lesson 4) and a skill (lesson 7) call these functions for you.

In lesson 3 the seed is the solver's starting guess. Try changing it while
keeping the target fixed. Several joint configurations can put the tool at
the same point because this task leaves the orientation free.

## 🔎 Who controls the next step?

| Program | Your code supplies | What to check |
|---|---|---|
| 6. [DropCube](06-DropCube.cpp) | A free cube, a floor and one clock for both bodies | After 3 s the cube centre is below 0.1 m and the arm has moved. |
| 7. [RunSkill](07-RunSkill.cpp) | A named skill and a 10 s deadline | The skill succeeds and the joint reaches 0.5 rad. |

Compare lessons 1 and 7. In lesson 1, your program chooses how
long to drive the joint. In lesson 7, `robotik::run` steps the skill and
returns when it ends or the deadline expires. Both programs read the
measured angle separately.

## 🧩 From a skill to a scenario

| Program | What decides the next action? | Observable result |
|---|---|---|
| 8. [WriteSkill](08-WriteSkill.cpp) | [Wave](Wave.hpp) changes direction when the joint reaches its target. | Two runs of the same skill finish near −0.5 rad. |
| 9. [BehaviorTree](09-BehaviorTree.cpp) | The [HelloWorld sequence](../doc/tutorials/HelloWorld/scenarios/skills.bt.yaml) chooses Home, Wave, Home. | The tree succeeds and Wave actually ran. |
| 10. [RunScenario](10-RunScenario.cpp) | The scenario file of a plugin. Your code gives its path. | HelloWorld prints `PASS` after about 2 s. The example stops any run at 60 s. |

## 🧭 From a goal to a plan

| Program | What decides the next action? | Observable result |
|---|---|---|
| 11. [PlanAndReplan](11-PlanAndReplan.cpp) | Kairos plans with the [walk domain](walk.domain.pddl) and the executor checks the latest observation. | The accepted action is `(go c b)` after the start changes from a to c. |
| 12. [LearnFact](12-LearnFact.cpp) | The planner sorts the fruit with the facts that it knows. | The first attempt on the pear fails. After the retry the pear is inside the fruit box. |
| 13. [AskHuman](13-AskHuman.cpp) | Conversation asks for a missing object and checks the reply. | The tool call names the chosen cube. |

Lesson 11 uses a simulated search latency of 100 ms. Its navigation skill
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

## 🧠 Why does the first pear attempt fail in lesson 12?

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

## 🔌 From commands to feedback

14. [CustomBackend](14-CustomBackend.cpp) connects an ideal servo to a robot
    cell using only `robotik-runtime`. A single cycle copies a 0.3 rad target
    into the measurement. Compare this with lesson 1, where the simulated
    motor takes time to respond. A real driver must read its own encoder.

## 🔧 Two other entry points

- [15-CompiledRobot.cpp](15-CompiledRobot.cpp) uses a generated robot description
  and a driver with no motors. Run `make robotik-example-compiled-robot`
  then `"$bin/robotik-example-compiled-robot"` to print four wheel speeds.
- [16-ViewScenario.cpp](16-ViewScenario.cpp) attaches a viewer to the same package
  used in lesson 10. Run `make robotik-example-view` then
  `"$bin/robotik-example-view" "$hello"` with a display.

See [Four small programs](../doc/tutorials/02-four-small-programs.md) for
the layer boundaries and [Your first plugin](../doc/tutorials/04-your-first-plugin.md)
to turn a program into a reusable scenario.
