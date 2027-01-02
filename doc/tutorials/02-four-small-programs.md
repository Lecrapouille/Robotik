# 🧅 Four small programs, one per layer

[⏫ Tutorials](README.md)

Before you write a plugin, you want to know how much code RobotIK asks for, and what it does for you. RobotIK is cut in layers, and each layer works without the layers above it. Four of them give a program its entry point. In this tutorial you read and run four small programs, one per layer:

1. With the Robot layer, you move one joint of an arm.
2. With the Cell layer, you move an arm and drop a cube in one physics.
3. With the Mission layer, you run a skill on a robot and a cube.
4. With the Package layer, you load a scenario file, and RobotIK judges the run.

Each program uses the layer below it. At the end, you know which layer fits your project.

| Layer | Use it when you want to… | It manages |
| ----- | ------------------------ | ---------- |
| Robot | command one robot from your own loop | the robot model, its joints, its devices, the physics |
| Cell | move robots and objects in one physics, without a job | the robots, the objects, the shared physics, the true state |
| Mission | make robots do a job | the skills, the behavior trees, the plans, the beliefs |
| Package | describe and judge a mission in files | the scenario files, the assertions, the run report |

The other layers have no entry point of their own. Autonomy (the skills, the beliefs, the planner) runs inside a mission. Hal and Backends are for the people who connect a new physics engine or a real robot ([Architecture](../architecture/02-the-layers.md)).

![The layers from the top: Viewer on Package. Package combines Cell and Mission. Cell uses Sim, Sim uses Backends and Robot. Mission uses Autonomy, Autonomy uses Robot. Backends and Robot use Hal, and Hal uses Common.](../architecture/images/layers.svg)

Read the diagram from the bottom to the top. The four programs of this tutorial start at four boxes: Robot, Cell, Mission and Package. Each box uses only the boxes below it, so a program written on Robot does not need Mission, and a program written on Package uses all the boxes below it.

A robotic cell (cell) is the robots and the objects that share a world. A mission is the job that the robots of a cell do. A skill is one behaviour of the robot, for example "move a joint to an angle". The [glossary](../reference/glossary.md) defines the other words. If robots are new to you, read [Robotics in ten minutes](../concepts/01-robotics-in-ten-minutes.md) first.

## ▶ Run the four programs

For a standalone program, choose a [C++ example](../../examples/README.md). Lessons [01](../../examples/01-MoveJoint.cpp), [08](../../examples/08-DropCube.cpp), [11](../../examples/11-RunSkill.cpp) and [16](../../examples/16-RunScenario.cpp) illustrate the four layers below. Lesson 16 opens the HelloWorld plugin. The corresponding test supplies the behavior in C++.

Build RobotIK and its tests as [Getting started](01-getting-started.md#-build) shows. Then run this command from the root of the repository:

```bash
./build/linux-gcc-debug/bin/RobotIK-tests --gtest_filter='OpenRobotScene.MovesAJointInAFewLines:OpenSimulatedCell.RobotsAndObjectsMoveWithoutAJob:LayerExamples.TaskRunsOneSkill:LayerExamples.PackageScenarioFile'
```

The last lines of the output are:

```text
[==========] 4 tests from 3 test suites ran. (227 ms total)
[  PASSED  ] 4 tests.
```

No window opens: the four programs run without a display. Each test reads the joint positions or the state of the world to know what happened.

The examples use code from [TestOpenRobotScene.cpp](../../tests/Robot/TestOpenRobotScene.cpp), [TestOpenSimulatedCell.cpp](../../tests/Cell/TestOpenSimulatedCell.cpp) and [TestLayerExamples.cpp](../../tests/Examples/TestLayerExamples.cpp). Open these files to see the includes. The tests provide these helpers.

- `repoFile` makes a path from the root of the repository.
- `EXPECT_EQ` and `EXPECT_NEAR` compare a result with the expected value.

A function that loads a file returns a `Result`: the value, or a message that tells what went wrong. A test takes the value with `robotik::require(result)`: if the load fails, it throws the message and GoogleTest shows it. In a function that returns a `Result`, pass the message on with `ROBOTIK_TRY_LET` instead. [Errors](../reference/api/result.md) explains the two forms.

## 🦾 1. Move a joint: the Robot layer

![Robot layer: command joint2, step the physics, then read its measured position.](images/robot-joint-loop.svg)

A [URDF](../reference/glossary.md#-robot) file describes the links and joints of the arm. Open the model and bind the shoulder once. This version of the first test uses the same `axis` function as [lesson 02](../../examples/02-CommandJoints.cpp).

```cpp
using namespace robotik::literals;
auto scene = robotik::require(robotik::RobotScene::open(
    repoFile("data/packs/robotik.robots.generic.arm6/robot_6axis.urdf").string()));
auto const shoulder = robotik::require(
    robotik::axis<robotik::Radians>(scene->robot().joints(), "joint2"));

shoulder.moveTo(0.3_rad);
EXPECT_EQ(scene->run(4.0_s), robotik::RobotRuntime::StepStatus::OK);
EXPECT_NEAR(shoulder.position().value(), 0.3, 0.02);
```

If you know the robot at build time, [lesson 01](../../examples/01-MoveJoint.cpp) gets the same axis from `arm.shoulder()`. Compare the [two setup options](../reference/api/joints.md#-get-an-axis). The command and the measurement stay the same.

`moveTo` stores a target. `run` advances the physics in steps of 0.01 s. After four simulated seconds the measured angle should be within 0.02 rad of the target. For a controller that reads a sensor between steps, call `step(dt)` in a loop.

**Try it.** Reduce the duration in [01](../../examples/01-MoveJoint.cpp) to one step of 0.01 s. The step can succeed while the position check fails. Restore the duration, then [change how the program obtains the shoulder](../guides/command-a-joint.md). Which lines of the movement have to change?

## 🏭 2. Robots and objects in one physics: the Cell layer

The second program puts the arm and a cube in one world. The cube is a free body 1 m above the floor, and the physics is `rigid`: MuJoCo moves the arm and the cube together. There is no skill and no controller: the program commands the joint itself, as in the first program.

```cpp
auto opened =
    robotik::require(robotik::SimulatedCell::open(armAndCube()));
robotik::SimulatedCell& cell = *opened;
auto const shoulder = robotik::require(
    robotik::axis<robotik::Radians>(cell.robot().joints(), "joint2"));
shoulder.moveTo(0.3_rad);
opened->run(3.0_s);
EXPECT_NEAR(shoulder.position().value(), 0.3, 0.02);
EXPECT_NEAR(cell.requirePose("cube").position.z, 0.02, 0.005); // on the floor
```

[DropCube](../../examples/08-DropCube.cpp) builds the same world twice. Compare `worldInCpp()` with the YAML beside it. Both descriptions feed the same `drop` function. The cube should reach the floor in both runs.

`armAndCube()` returns a `CellDesc`: the description of what exists. `parseWorld` reads it from a text, with the words of a [world file](../reference/02-world-file.md) and the key `physics` of a [scenario](../reference/04-scenario-file.md):

```cpp
return robotik::require(robotik::parseWorld(R"(
    physics: { fidelity: rigid }
    floor: true
    entities:
      - { id: arm, use: robotik.robots.generic.arm6.arm_6axis }
      - id: cube
        type: body
        physics: free
        mass: 0.1
        shape: { type: box, size: [0.04, 0.04, 0.04] }
        pose: { position: [1.0, 0.0, 1.0] }
)"));
```

`use` takes a robot of an [asset pack](../reference/03-asset-packs.md) with its home posture and its actuators. `SimulatedCell::open` builds the world, the robots, the cube and the physics, then starts the first episode.

`cell.requirePose("cube")` reads the true pose of the cube. A program, a test or a reward may read it. A skill never does: it reads beliefs, in the Mission layer.

Use this layer if your program has its own control loop and needs objects, a floor or several robots in the same physics.

## 🔧 3. Run a skill: the Mission layer

![Mission layer: register Raise, then run the mission until the skill succeeds or the time limit is reached.](images/task-skill-run.svg)

The third program has the same two items, and the cube sits on the floor. What the robots must do (a behavior tree or goals) would go in a `MissionSpec`; this program needs none. The program opens a mission on this world, adds a skill and runs it:

```cpp
// Describe the arm and the cube, then build their world.
auto opened = robotik::require(
    robotik::Simulation::openWorld(robotik::require(robotik::parseWorld(R"(
        entities:
          - { id: arm, use: robotik.robots.generic.arm6.arm_6axis }
          - id: cube
            type: prop
            shape: { type: box, size: [0.04, 0.04, 0.04] }
            pose: { position: [0.4, 0.2, 0.02] }
    )"))));
robotik::Mission& mission = opened->mission();

// Register Raise and run it with a ten-second limit.
auto const shoulder = robotik::require(
    robotik::axis<robotik::Radians>(opened->cell().robot().joints(), "joint2"));
auto const raise = mission.skills().add<robotik::MoveJointSkill>(
    { .name = "Raise" }, shoulder, robotik::Radians(0.5));
EXPECT_EQ(robotik::run(*opened, raise, robotik::Seconds(10.0)), robotik::SkillState::Succeeded);
```

The `id` is the name of the item in the world. Positions are in metres, with z up: the centre of the cube is 2 cm above the floor. For a robot alone, `Simulation::openRobot("robotik.robots.generic.arm6.arm_6axis")` replaces the text.

`Simulation::openWorld` builds the world and its physics, without a window. The mission belongs to `opened`: keep `opened` alive while you use `mission`.

`add<MoveJointSkill>` registers a skill named `Raise` that moves `joint2` to 0.5 radians. The skill does not start yet. It reserves the arm by itself, because it knows the joint that it moves: another skill cannot move the arm at the same time. `run` asks the scheduler to start it, then steps the mission until the skill ends. The skill succeeds when the measured position of the joint reaches its target.

The ten seconds are a limit of simulated time. If the skill has not ended at the limit, `run` returns `Waiting` or `Running`. Test the returned state before the next step of your program.

Use this layer without a controller if your C++ code chooses the next skill. A behavior tree or a plan uses the same scheduler to run its skills.

A mission can also receive a goal instead of a skill, with `robotik::run(*opened, "(sorted apple)", 60.0_s)`: a planner then chooses the skills. [A robot that reasons](13-a-robot-that-reasons.md#-the-same-robot-without-a-plugin) shows such a program.

Compare [lesson 01](../../examples/01-MoveJoint.cpp) with [lesson 11](../../examples/11-RunSkill.cpp). In the first, your program chooses how long to advance the scene. In the second, the skill can finish before the deadline. Both programs check the measured angle.

## 📦 4. Load a scenario: the Package layer

In the first three programs, C++ code builds the world and tells what a success is. A scenario file tells the same in YAML: the world, the time limit, and the assertions that must hold. Here is [hello.scenario.yaml](../../doc/tutorials/HelloWorld/scenarios/hello.scenario.yaml):

![Package layer: scenario files and scenario logic feed the simulation; assertions determine whether the run passes.](images/package-scenario-verdict.svg)


```yaml
scenario:
  id: hello
  description: Count the simulation steps, then stop after two seconds.
  world: worlds/arm.world.yaml
  seed: 1
  timeout: 30
  assertions:
    - controller.success
    - (> hello.ticks 100)
    - (< time 3)
```

The test also has a small scenario logic, `HelloLogic`. It counts the steps, publishes the count as the metric `hello.ticks`, and tells success after two seconds of simulated time. The program loads the file and steps the simulation until the run ends:

```cpp
robotik::Scenario scenario = robotik::require(robotik::loadScenario(
    repoFile("doc/tutorials/HelloWorld/scenarios/hello.scenario.yaml"), testAssets()));

HelloLogic logic;
auto opened =
    robotik::require(robotik::Simulation::open(std::move(scenario), &logic));

EXPECT_TRUE(opened->run(robotik::Seconds(10.0)));
EXPECT_EQ(opened->outcome(), robotik::Simulation::Outcome::ControllerSucceeded);
```

`testAssets()` tells where the robot models are. `std::move(scenario)` moves the descriptions of the cell and of the mission into the simulation. `Simulation::open` builds the simulation and its world, without a window: nothing is drawn. A world that cannot be built, or an assertion that does not compile, is a message, thrown by `require`. Keep `logic` alive as long as you use `opened`. With a file path instead of a `Scenario`, `open` loads the file itself.

`run` steps the mission and evaluates the assertions after each step, until the run ends or ten simulated seconds pass. It returns true when the run ended and all the assertions hold. `outcome()` tells why the run ended. `simulation().passed()` tells if all the assertions hold. The two are different: a controller can succeed and an assertion can still fail.

The C++ code publishes a number, and the YAML file says what a good number is. To change `(> hello.ticks 100)`, you edit the file and you do not compile again. The Package layer reads the files and judges the run. The Mission layer below it still runs the mission and its skills.

### 🗂 What the YAML files hide

The scenario file is short, but the layers of the first three programs are still there. The files describe them, and the Package layer builds them for you. When it loads `hello.scenario.yaml` and its world file, it makes the same objects that programs 1 to 3 made in C++:

| In the files | Layer | In this tutorial, the C++ that the files replace |
|--------------|-------|--------------------------------------------------|
| The world file, an entity of `type: robot`: its `model`, its `home`, its `actuators` | Robot | Program 1: open the URDF file, find the joints, give them targets |
| The world file, the other entities (a cube, a box); the key `physics` of the scenario | Cell | Programs 2 and 3: the text given to `parseWorld`, and the shared physics |
| The scenario file, the keys `controller` (a `behavior_tree`), `mission` (goals for the planner) and `perception` | Mission | Program 3: the mission, and the code that chooses the skills and runs them |
| The scenario file, the keys `seed`, `timeout` and `assertions` | Package | Program 4: the end of the run and its verdict |

A world file is the text of programs 2 and 3, in its own file. The keys `controller` and `mission` replace the calls to `robotik::run`: a behavior tree or a planner chooses the next skill. Read each key of a YAML file with this table: it tells you which layer reads the key, and where to look when the key does not do what you expect.

The lower layers stay available. A scenario logic still gives targets to the joints (Robot), reads the true pose of an object for a metric (Cell), and registers skills on the scheduler (Mission). The files only save you the code that builds them.

The simulator and robotik-run step the simulation for you. They load your scenario logic and your files from a plugin: [Your first plugin](04-your-first-plugin.md) shows how.

## 🧅 Which layer for your project?

| Your project | Layer | You write |
|--------------|-------|-----------|
| A program that already has its own control loop, for one robot | Robot | the loop: commands, steps, measures |
| The same, with objects, a floor or several robots in one physics | Cell | the loop and the description of the world |
| A C++ program that chooses the skills of a robot cell | Mission | the cell and mission descriptions, the skills, the order |
| A mission to test in CI, to show in the simulator, or to use for learning | Package | a plugin: YAML files and a scenario logic |

Most projects use the Package layer, because the hosts (the simulator and robotik-run) then do the loop, the window and the report for you. The next tutorials use it. The other layers stay available inside a plugin: a scenario logic commands the joints of the Robot layer, and registers skills on the scheduler of the Mission layer.

## 🔗 Next

- Change the world and the scenario without C++: [A cube in a box](03-a-cube-in-a-box.md).
- Write your own scenario logic: [Your first plugin](04-your-first-plugin.md).
- Look up a class of the four programs: [API reference](../reference/api/README.md); which library holds it: [The layers at a glance](../architecture/README.md#-the-layers-at-a-glance).

Next: [A cube in a box](03-a-cube-in-a-box.md).
