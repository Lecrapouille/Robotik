![RobotIK](doc/logos/RobotIK.png)

# 🤖 RobotIK

**RobotIK unifies a robot's software stack in one C++ library, spanning motor control up to language models. Write the mission once; scenarios take care of the rest: 3D preview, continuous integration, reinforcement learning, third-party simulators, and the real robot.**

<p align="center">
  <a href="https://lecrapouille.github.io/Robotik/robotik-sim.html"><b>▶️ Try the simulator in your browser</b></a>
</p>

> [!WARNING]
> The browser version has no MicroDuck, no humanoid robot (HumanoidWalk) and no language models (LLM). For these, use the [Linux desktop version](doc/tutorials/01-getting-started.md).

RobotIK covers the software of a robot in layers that work alone:

| Layer | What it does |
|-------|--------------|
| 🔌 Hardware abstraction (HAL) | one interface for a simulated or a real robot: joint commands in, measures out |
| ⏱️ Real-time robot | joints, sensors, kinematics, trajectories; no allocation, lock or exception in the control loop |
| 🧭 Autonomy | skills with shared resources, beliefs, behavior trees, PDDL planning with replanning |
| 💬 Dialog | a language model turns a request into a checked goal; it never drives the motors |
| 🎬 Scenarios | worlds, faults, assertions, experiments, reports: the mission becomes a test |

Other robotics libraries and frameworks already cover one of these layers: ROS 2 carries the messages, Pinocchio computes the kinematics, MuJoCo simulates the physics, BehaviorTree.CPP runs the trees. What RobotIK adds is the **scenario layer** over the whole stack: a YAML file says what happens to the robot (a camera breaks, a cube moves, a person talks) and what counts as success. The same scenario runs in the RobotIK simulator, headless in CI, as a reinforcement learning environment, or [in another simulator](doc/reference/10-external-simulator.md) that computes the physics while RobotIK runs the mission and judges it.

From Python, use [PyRobotIK](https://github.com/Lecrapouille/PyRobotIK). It loads the RobotIK libraries through their C interface, with no C++ to compile, and gives the same scenarios as Python objects. You drive a robot from a script, run a scenario or an experiment and read its verdict, train a policy on many copies of a scenario stepped by C++ threads (Gymnasium environments with NumPy arrays), and watch the run in a 3D window. It also connects RobotIK to a simulator written in Python. The scenario files and the verdicts are the same as in C++.

> [!IMPORTANT]
> **Project status** — The API is still in gestation and changes frequently. Missions run in simulation or with test drivers. Drivers for physical motors and a ROS 2 bridge are the next steps.

## 👶 New to robotics?

If robotics is new to you, read these pages first:

| 🎓 New to robotics? | 🚀 Ready to start? | 🎨 Read RobotIK diagrams |
|:-------------------:|:------------------:|:--------------------:|
| [Robotics in ten minutes](doc/concepts/01-robotics-in-ten-minutes.md) | [The first tutorial](doc/tutorials/01-getting-started.md) | [The code of the colours](doc/README.md#-read-the-diagrams) |

---

## 🤔 What is RobotIK for?

How do you know a robot still does its job after you change the code? An arm picks up a red cube and drops it into a box. To make it a test, give it 30 seconds, require an empty gripper at the end and no collision during the run.

Now [turn the wrist camera off](demos/PickAndPlace/scenarios/pick_and_place_faults.scenario.yaml) for the first second. Does the arm wait for a fresh observation or move without one? Pause in the 3D simulator at the first failed attempt, or run the same test without a window after every commit: both use the same decision and control code.

![The 3D simulator draws the simulated world with librobotik-viewer. Automated tests run it without a window. Python programs reach it through the C API robotik-c. A standalone program uses the same decision and control code with a test driver. Drivers for physical motors and sensors are planned.](doc/architecture/images/robotik-backends.svg)

The first row lists the programs that use RobotIK:

- the **3D simulator** (`robotik-sim`): watch, pause and inspect the tree, the skills and the beliefs;
- the **automated tests** (`robotik-run`): the same scenario without a window; the exit code gives the verdict;
- **Python**, through the C interface `robotik-c`: for example to train a robot ([PyRobotIK](https://github.com/Lecrapouille/PyRobotik));
- a **robot program**: your own C++ program, with a test driver today, and drivers for real motors and sensors later.

The rows below are the libraries. The **simulated world** knows the truth (where the cube really is) and judges the run. The **decisions** and the **robot control** see only what the sensors tell, so the same code can run on a real robot ([The big picture](doc/architecture/01-the-big-picture.md)).

On a real robot, the control loop must finish on time at every period, often one millisecond (**hard real time**). The robot code therefore allocates no memory, takes no lock and throws no exception once the robot runs, and the build checks it (`make rt-witness`, `make check-no-exceptions`, `make check-layers`: [The real-time core](doc/architecture/14-the-real-time-core.md)). A mission already runs without the simulator, with a test driver ([Run a mission without the simulator](doc/guides/run-a-mission-without-the-simulator.md)).

- Done: behavior trees, PDDL planning with replanning, skills with resources and priorities, fault injection, assertions, experiments, reinforcement learning environments, dialog with a language model, rules in Prolog, roles that plan and ask questions, GRAFCET controllers with the cycle time of a cell (`--check`, `--flowshop`).
- In progress: a hardware driver, a real-time thread for the motors apart from the decisions ([real-time core](doc/architecture/14-the-real-time-core.md)), Prolog to query the world.

## 🧱 Which layer do you need?

A **mission** is the job of the robot. Its actions, the **skills**, are in C++. The **world** file lists the robot and the objects; the **scenario** file says what happens and how to judge the result. You do not have to start with these files.

RobotIK is cut in **layers**, as a building is cut in floors: each layer uses only the layers below it and works without the layers above it. The table at the top of this page lists them. The diagram shows them from the bottom, with the classes that open each one:

![The layers of RobotIK from the bottom: the hardware abstraction (HAL) over MuJoCo or the drivers of the motors and sensors, the real-time robot (RoboticCell), autonomy (Mission), the optional dialog, and the scenarios (Simulation, SimulatedCell, RobotScene), used by the 3D simulator, the tests and Python. A robot program uses Mission and RoboticCell directly.](doc/architecture/images/stack.svg)

Start with the lowest layer that does your job. Each class in the next table opens a layer and builds the layers below it:

| You want to… | Open | What you get | Library |
|--------------|------|--------------|---------|
| move one robot | `robotik::RobotScene::open`, with a URDF or the name of a robot of an asset pack | the robot, its tool, its joints and sensors, in a physics simulation, without a world file nor a plugin | simulation |
| put robots and objects together | `robotik::SimulatedCell::open`, with the list of robots and objects | one physics for all, and the true state of the world | simulation |
| give a job to robots | `robotik::Mission` on a `robotik::RoboticCell` (real robots), or `robotik::Simulation::openWorld` (simulated) | skills, a behavior tree or a PDDL plan, beliefs; the same decision code in both cases | autonomy |
| test a job with files | `robotik::Simulation`, with a scenario and its plugin | faults, assertions, experiments, reports: what the simulator and `robotik-run` use | simulation |

[Four small programs](doc/tutorials/02-four-small-programs.md) writes one program for each row. A program that drives motors links `librobotik-runtime` alone ([The layers](doc/architecture/02-the-layers.md)).

## 🧭 How does the robot decide what to do?

"Put the red cube in the box" says what you want, not how to find the cube nor what to do if the grasp fails. Write the steps yourself, or give a goal and let the planner choose them. A behavior tree says when to try again or stop. With dialog enabled, a language model turns a request in everyday words into a goal.

![A person or a scenario gives a goal. A planner chooses actions, a behavior tree handles failures and skills send commands to the robot.](doc/images/decision-layers.svg)

Each of these layers is optional and uses the one below it ([The decision layers](doc/concepts/README.md#-decide-what-to-do)).

Words, rules and gestures are three kinds of knowledge, and one tool is good at each. A **language model** reads what a person says and fills a form. **Logic** (PDDL and Prolog) finds what follows and which steps lead to the goal, and says "unknown" instead of inventing. A **skill** moves the arm. Here is all the C++ of an arm that sorts a table this way ([Sorter](doc/tutorials/Sorter/src/Plugin.cpp)):

```cpp
void setup(robotik::Mission& p_mission) override
{
    // What it can do: Hover, Reach, Grasp and Release, for every object.
    robotik::addGripperSkills(p_mission.skills(), p_mission.cell().robot());

    // What it sees, what a person may tell it, and ask for.
    robotik::PlanningDomain& domain = p_mission.planning();
    domain.observe("holding", robotik::observers::isHolding);
    domain.observe("hand_empty", robotik::observers::isHandEmpty);
    domain.observe("in", robotik::observers::isInside);
    domain.ask("belongs", "Where does the {0} go?");
    domain.offer("sorted");

    // How an action of the plan becomes skills.
    domain.bind("pick", { "Hover({0})", "Reach({0})", "Grasp({0})", "Hover({0})" });
    domain.bind("place", { "Hover({1})", "Release" });
}
```

One rule in Prolog says that a thing goes where the things of its kind go. When somebody asks for the apple, the robot has no example of a fruit: it asks where the apple goes, then knows for the pear. No line says when to ask ([A robot that reasons](doc/tutorials/13-a-robot-that-reasons.md)). A goal does not need a name either: with `(exists (?c - cup) (and (clean ?c) (on ?c table1)))`, "a clean cup on this table", the planner chooses the cup, and another one if the first is gone. Which piece to use for which job, and how to organise a project: [Which piece for which job](doc/concepts/14-which-piece-for-which-job.md).

Start with the [small C++ programs](doc/examples/README.md) to inspect an arm and move a joint.

Other examples: [a reception robot that greets visitors](demos/Reception), [two arms](demos/DualArm) where one holds a tray while the other drills it.

What about a vision-language-action model (VLA), such as π0 or GR00T, which reads the camera images and a sentence and gives the joint commands? In RobotIK, a VLA takes the place of a skill: the `tick` of the skill asks the network for the next commands. The demos already run learned networks this way: the walks of [HumanoidWalk](demos/HumanoidWalk) and [MicroDuck](demos/MicroDuck) are ONNX policies inside a skill. The layers above keep their jobs. The scheduler gives the arm to one skill at a time and stops it when its camera fails. The tree or the planner chains several short tasks. The scenario judges the VLA with the same assertions as a skill written by hand. A world model, which predicts what the next images or states will be, can be used in the same way inside a skill.

## 🔗 RobotIK with other simulators

With the [external simulator protocol](doc/reference/10-external-simulator.md), another simulator computes the motion and RobotIK runs the mission and checks the result:

- **MicroDuck** — RobotIK [controls Pollen Robotics' MicroDuck simulator](demos/MicroDuck/README.md#-control-the-official-pollen-simulator): steer the duck from a panel, or run a test that checks it walks forward.
- **Lucky Engine** — work in progress [controlling Lucky Engine](https://luckyrobots.com/): currently can read the joints of a Panda arm in Lucky Engine over gRPC and sends them to RobotIK through PyRobotIK, which runs a scenario and checks that the arm moves.
- **Mirokaï** — RobotIK drove scenarios for Enchanted Tools' Gazebo simulator of Mirokaï through [PyRobotIK](https://github.com/Lecrapouille/PyRobotik), its Python client.
- **ROS 2** — a bridge is planned, so that ROS simulators and drivers can be used with RobotIK scenarios.

## 🤖 RobotIK for real robots

In gestation! Contributions are welcome for running RobotIK on real robots such as [MicroDuck](https://github.com/pollen-robotics/microduck), [SO-ARM101](https://github.com/TheRobotStudio/SO-ARM100) and [Roboparty](https://github.com/Roboparty).

---

## ✨ How does RobotIK compare with other tools?

| | 🤖 RobotIK | ROS 2 + Gazebo / RViz | SkiROS2 | Isaac Lab-Arena | Intrinsic Flowstate | MuJoCo or PyBullet scripts |
|---|---|---|---|---|---|---|
| What you install | C++ libraries, plain `make` | ROS 2 distribution, middleware | ROS 2 + SkiROS2 | Isaac Sim and Isaac Lab, an NVIDIA GPU | nothing: a web application, closed source | a Python package |
| What you test | a whole mission: decisions, skills, faults | nodes, by hand | skills, by hand | one learned policy, on many tasks | an industrial cell, in simulation before the hardware | your script |
| Mission as a test | ✅ scenario with assertions, PASS/FAIL, JSON report | by hand (launch tests) | by hand | ✅ metrics and progress of the subtasks | — | by hand |
| Scenario file (world, faults, variants, seeds) | ✅ world / scenario / experiment YAML | world files, no scenario standard | world model, no scenario file | tasks made of scenes, objects and robots, with variations | a scene editor | your script |
| Skills with resources, priorities, preemption | ✅ `SkillScheduler` | by hand | ✅ | ❌ one policy | skills from a catalog | ❌ |
| Behavior tree and PDDL planner | ✅ both, with replanning | Nav2 BT, PlanSys2 (separate) | ✅ | ❌ | behavior trees | ❌ |
| One window to debug tree, plan, skills, resources, beliefs | ✅ the simulator workspaces | several tools | partly | — | ✅ the web editor | ❌ |
| Belief vs ground truth | ✅ skills see beliefs, assertions see truth | by convention | world model | — | — | ❌ |
| Fault injection | ✅ in the scenario file | by hand | by hand | changes of the scene (sensitivity analysis) | — | by hand |
| Headless and parallel (CI, RL) | ✅ same scenario, N environments | heavy | heavy | ✅ on the GPU, several computers | — | ✅ |
| Distributed robots, ROS ecosystem | ❌ not the goal (ROS 2 bridge planned) | ✅ | ✅ | — | — | ❌ |

A dash means that the tool does not document it, or that it is not its goal.

SkiROS2 is a skill platform for distributed robots in ROS, with a semantic world model. RobotIK is a C++ stack without middleware, from the joint loop to the mission, where every mission can be tested by scenarios. If you live in ROS 2, SkiROS2 fits well; if you want a self-contained program you can test in CI, RobotIK does.

[Isaac Lab-Arena](https://developer.nvidia.com/isaac/lab-arena) (NVIDIA, open source) evaluates one learned policy, such as a VLA, on many tasks at the same time on the GPU, and finds the subtask where it fails. RobotIK tests a whole mission, where such a policy is one skill among others, and runs on a processor without a GPU. The two can work together: a policy evaluated in Isaac Lab-Arena becomes a skill that a RobotIK scenario judges inside the mission.

[Intrinsic Flowstate](https://intrinsic.ai/flowstate) (Intrinsic, an Alphabet company) is a web platform to build industrial cells: a scene editor, behavior trees, a catalog of skills, a simulation before the move to the hardware. RobotIK covers the same steps, but it is open source, runs on your computer, and makes every mission a test with assertions, faults and experiments.

What RobotIK does not do yet: drive physical motors, draw without a window or run a learned policy (ONNX) on another OS than Linux, simulate grasps by friction (`contact` fidelity), or connect to ROS.

[Explore the demos](doc/case-studies/README.md) to see how the same tools apply to a mobile robot, a pair of arms or a walking humanoid.

---

## 👀 What a RobotIK plugin looks like

[Learn RobotIK through the demos](demos/README.md). Follow a part through a factory, then test how a guide reacts when its visitor stops.

A **plugin** is the package of one robot project: a folder with its C++ skills (built into a shared library), its world and scenario files, and a `plugin.yaml` manifest that lists them. RobotIK itself knows no robot task. The simulator and `robotik-run` find the built plugins, load their library and show their scenarios in the menus. Every demo is a plugin, and so is your own project ([Plugins](doc/reference/01-plugin.md), [Your first plugin](doc/tutorials/04-your-first-plugin.md)).

Take the [PickAndPlace demo](demos/PickAndPlace): a camera on the wrist locates a cube and a suction cup picks it up.

```text
📦 demos/PickAndPlace/
┣ 📄 plugin.yaml     ⬅️ the name of the plugin and the list of its scenarios
┣ 📂 worlds/         ⬅️ what exists
┣ 📂 src/            ⬅️ the skills, in C++
┣ 📂 scenarios/      ⬅️ what happens and what is checked (+ the behavior tree)
┗ 📂 experiments/    ⬅️ the variants to compare
```

A larger plugin can put its behavior trees, PDDL domains and GRAFCETs in a `controllers/` folder; PickAndPlace keeps them next to its scenarios. The sections below follow the diagram from top to bottom. Paths start at the folder of `plugin.yaml`. A scenario names its world and its optional files; a world takes its robots from an asset pack shared by plugins ([Worlds, scenarios and experiments](doc/concepts/02-worlds-scenarios-experiments.md)).

![plugin.yaml, an experiment and a factory name scenarios. A scenario names its world and optional files: behavior tree, PDDL domain, story, dialog script, trajectories, GRAFCET. A world takes its robots from an asset pack: a robot file and a URDF.](doc/images/plugin-files.svg)

### 📄 1. plugin.yaml: the list of scenarios

The manifest names the plugin, its C++ library, the asset packs it uses and the scenarios it offers in the menus:

```yaml
# plugin.yaml
plugin:
  id: robotik.pick_and_place
library:
  entrypoint: librobotik_pick_and_place.so
resources:
  packs:
    - { id: robotik.robots.generic.arm6, version: "1.0" }
scenarios:
  entries:
    - { id: pick_and_place_faults, file: pick_and_place_faults.scenario.yaml, menu: Behavior tree }
```

All the keys, and how a host finds and loads a plugin: [Plugins](doc/reference/01-plugin.md). To write one: [Your first plugin](doc/tutorials/04-your-first-plugin.md).

### 🎬 2. The scenario: what happens, and what is checked

The scenario names its world and its behavior tree, then adds the faults and **the assertions that decide whether the mission succeeded**. Here, the camera breaks at 0 s, comes back at 1 s, and breaks for good at 3 s:

```yaml
# scenarios/pick_and_place_faults.scenario.yaml
scenario:
  id: pick_and_place_faults
  world: worlds/pick_place_cell.world.yaml
  seed: 7
  controller:
    behavior_tree: scenarios/pick_and_place.bt.yaml
  perception: { fidelity: truth }
  faults:
    - { at: 0.0, resource: wrist_camera, action: disable }
    - { at: 1.0, resource: wrist_camera, action: restore }
    - { at: 3.0, resource: wrist_camera, action: disable }
  assertions:
    - controller.success
    - (inside red_cube box)
    - (== (holding gripper) 0)
    - { condition: (== (collision_count robot) 0), phase: always }
    - (< time 30)
```

The run passes when every assertion holds. A short assertion is judged at the end of the run; `phase: always` judges it at every step. The assertions read the true state of the simulated world, never what the robot believes:

| Assertion | When | It holds when |
|-----------|------|---------------|
| `controller.success` | at the end | the behavior tree ended with `SUCCESS` |
| `(inside red_cube box)` | at the end | the cube is really inside the box, whatever the robot thinks |
| `(== (holding gripper) 0)` | at the end | the vacuum cup holds nothing: the cube was released |
| `(== (collision_count robot) 0)` | at every step | the robot never touched anything it must not touch |
| `(< time 30)` | at the end | the run took less than 30 s of simulated time |

The conditions are written as simplified PDDL (Lisp syntax): the operator comes first inside the parentheses, so `(< time 30)` reads "time < 30". RobotIK compiles them when it loads the file: a typo is a load error. All the keys: [The scenario file](doc/reference/04-scenario-file.md), [Assertions](doc/reference/04-scenario-file.md#-assertions).

### 🌍 3. The world: what exists

The [world file](demos/PickAndPlace/worlds/pick_place_cell.world.yaml) puts the cube on the table. The `use` line loads the arm and its camera from an asset pack. The two ranges let the starting position vary by 2 cm in each direction.

```yaml
# worlds/pick_place_cell.world.yaml
world:
  id: pick_place_cell
  entities:
    - id: robot
      use: robotik.robots.generic.arm6.arm_6axis_camera
    - id: red_cube
      type: prop
      kind: cube
      shape: { type: box, size: [0.04, 0.04, 0.04] }
      color: [0.9, 0.1, 0.1]
      mass: 0.05
      pose: { position: [0.40, 0.20, 0.02] }
      randomize: { x: [-0.02, 0.02], y: [-0.02, 0.02] }
```

All the keys: [The world file](doc/reference/02-world-file.md). Why the world, the scenario and the experiment are three files: [Worlds, scenarios and experiments](doc/concepts/02-worlds-scenarios-experiments.md).

### 🌳 4. The controller: in which order

The `controller:` of a scenario says who chooses the next skill. It takes one of these, at most (without one, the C++ logic of the plugin drives the robot):

| `controller:` | File | Use it when |
|---------------|------|-------------|
| `behavior_tree` | `x.bt.yaml` | you write the steps and the recovery yourself |
| `planner` | a goal and `x.domain.pddl` | you give a goal and let the planner choose the steps |
| `grafcet` | `x.grafcet.json` | an industrial cell with fixed steps and a cycle time to check |

A `story` (people who move and talk, `x.story.yaml`) and a `dialog` (a language model, `x.dialog_script.yaml` offline) are not controllers: they add to any of them. The keys: [The scenario file](doc/reference/04-scenario-file.md), [The PDDL planner: reference](doc/reference/06-pddl-planner.md), [GRAFCET](doc/reference/04-scenario-file.md#-grafcet).

Here an example of behavior tree. It only uses the names of the skills. It says the order, and what to do when a step fails:

```yaml
# scenarios/pick_and_place.bt.yaml (excerpt)
- UntilSuccess:
    attempts: 1000
    child:
      - Action:
          name: Detect(${object})
- Action:
    name: Approach(${object})
- Action:
    name: Reach(${object})
- Action:
    name: Grasp(${object})
```

`${object}` is a key: the scenario says which object, so one tree serves them all ([Keys in the names](doc/reference/05-behavior-tree-file.md#-keys-in-the-names)).

A scenario can specify a **goal**, such as "the cube must be inside the box". The PDDL planner chooses the actions, and the executor turns the plan into a behavior tree. If a step fails, the planner plans again ([The PDDL planner](doc/concepts/08-pddl-planner.md)). The nodes of a tree, and how a tree calls the skills: [Skills, the scheduler and behavior trees](doc/concepts/07-skills-and-behavior-trees.md).

#### 💬 The dialog script: from a request to a goal

The [PickAndPlace dialog](demos/PickAndPlace/scenarios/pick_and_place_chat.scenario.yaml) starts with a request to put a cube in the bin in human language. The robot asks which cube. When the person chooses red, the mission has enough information to request `(in red_cube box)`.

The language model picks one of the requests the program accepts and fills in its details; RobotIK checks them before the planner starts. The demo uses a [scripted model](demos/PickAndPlace/scenarios/pick_and_place_chat.dialog_script.yaml) to replay the conversation offline; the desktop hosts can [connect to a real model](doc/concepts/09-talking-to-the-robot.md).

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/PickAndPlace/scenarios/pick_and_place_chat.scenario.yaml --trace
```

### 🔧 5. The skills (C++): what the controller calls

A skill performs one action (simple or complex) the robot can do. Each time it runs, it reports whether it is still working, has succeeded or has failed. The [grasp skill](src/autonomy/Skills/ObjectSkills.cpp) turns on the vacuum and waits for the cup to hold something.

```cpp
Status GraspSkill::tick(RobotContext& p_context, robotik::Seconds p_dt)
{
    VacuumGripper* gripper = findGripper(p_context.robot, m_gripper);

    // turn on the vacuum
    gripper->setSuction(true);

    // Success when the vacuum holds:
    // the cup took the object it was sent to.
    if (gripper->isHolding())
    {
        gripper->setLabel(m_object);
        return Status::SUCCESS;
    }

    ...
    // return RUNNING while the robot is grasping
    // return FAILURE after a timeout or grasping failure
}
```

A skill sees only the robot and what the robot **believes** (`RobotContext`), never the true position of the cube: this is why it can run on a real robot. The cup senses suction, not which object it holds, so the skill writes the label. The test reads the true world to check which cube landed in the box.

When the run starts, the [plugin](demos/PickAndPlace/src/PickPlaceScenario.cpp) registers each skill with a name, the **resources** it needs (the arm, the gripper, the camera) and its conditions:

```cpp
skills.add({ .name = "Grasp(?object)",                       // one skill for every object
             .resources = { { gripper } },
             .priority = SKILL_PRIORITY,
             .preconditions = { { "gripper is empty", isGripperEmpty } } },
           [](Args p_args)                                   // makes "Grasp(red_cube)"
           { return std::make_unique<robotik::GraspSkill>(p_args[0]); });
```

The **skill scheduler** then makes sure that two skills never use the same arm at the same time, and stops a skill whose camera breaks. The steps to write your own: [Write a skill](doc/guides/write-a-skill.md); what to do when it fails: [Recover from a fault](doc/guides/recover-from-a-fault.md).

### ▶️ 6. Run the scenario

#### 🖥 In the 3D simulator

Open the scenario in **robotik-sim** to watch the robot and inspect the mission as it runs. Use the run bar to play, pause or advance one step at a time.

![robotik-sim showing the 3D scene and panels for inspecting a robot mission.](doc/images/simulator.png)

- 🤖 **Robot** lets you inspect joints, sensors and the tool.
- 🌳 **Mission** shows the behavior tree or plan, active skills, shared resources and assertions.
- 👁 **Autonomy** lets you compare the robot's beliefs with the simulated world and camera images.

Select a skill or resource to see its state in the Inspector. The [Getting started tutorial](doc/tutorials/01-getting-started.md) explains the controls and workspaces.

#### 💻 Without a window

From the repository root, run the same test without a window, as a continuous integration server would.

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/PickAndPlace/scenarios/pick_and_place_faults.scenario.yaml --trace
```

The last failed attempt and the next few steps show when the arm starts to move.

```text
  0.99 s  Detect(red_cube)  FAILED (unavailable: robot.wrist_camera)  (0 s)
  1.01 s  Detect(red_cube)  SUCCEEDED  (0.01 s)
  1.03 s  Approach(red_cube)  SUCCEEDED  (1.84 s)
  2.88 s  Reach(red_cube)  SUCCEEDED  (1.08 s)
  3.97 s  Grasp(red_cube)  SUCCEEDED  (0.01 s)
```

The arm finished in 9.05 s of simulated time, the five checks passed, exit code 0. Here `fidelity: truth` gives the cube's position while the camera works, without images: it tests the outage, not the detector ([See and grasp](doc/tutorials/09-see-and-grasp.md) does). The run is the same with or without a window ([Simulated and real sensors](doc/concepts/12-simulated-and-real-sensors.md)).

### 🧪 7. The experiment: the same task, several ways

The [experiment](demos/PickAndPlace/experiments/pick_and_place.experiment.yaml) runs the job with four variations. It tests the original setup, a wider range of starting positions, a cube that falls under gravity and a camera outage at startup.

Each variation uses the same three seeds. A seed determines the random choices for a run, so you can repeat a failure.

```yaml
# experiments/pick_and_place.experiment.yaml (excerpt)
experiment:
  id: pick_and_place_experiment
  seeds: [11, 12, 13]
  cases:
    - id: nominal
      scenario: scenarios/pick_and_place.scenario.yaml
    - id: wide_layout
      scenario: scenarios/pick_and_place.scenario.yaml
      overrides:
        world.entities.red_cube.randomize: { x: [-0.05, 0.05], y: [-0.05, 0.05] }
    - id: rigid
      scenario: scenarios/pick_and_place.scenario.yaml
      overrides:
        scenario.physics.fidelity: rigid
  evaluation:
    metrics: [ time, (collision_count robot), (distance red_cube box) ]
```

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/PickAndPlace/experiments/pick_and_place.experiment.yaml
```

The last line gives the result across all four cases.

```text
pick_and_place_experiment: 12/12 runs passed
```

`--report results.json` writes every run and every metric, to compare strategies or follow a regression. All the keys: [The experiment file](doc/reference/08-experiment-file.md).

The other demos: a painter that draws strokes on a canvas, a mobile robot following a line, a fly brain avoiding obstacles, a humanoid walking with a learned policy ([Case studies: the demos](doc/case-studies/README.md)).

---

## 🔬 Physics and Perception: as simple as your question

A simulation does not need to be perfect; it needs to answer **your** question. Checking that a plan is right does not need the cube to bounce; checking that it lands in the box does. A scenario chooses how finely objects are simulated, and **the skills, the tree, the planner and the assertions stay the same** at every level:

| Level | When the robot grasps | When it releases | Use it to |
|-------|-----------------------|------------------|-----------|
| `abstract` (default) | the object simply follows the tool | the object is put at the bottom of the container, no fall | check the logic and the plan, fast |
| `rigid` | the object is a rigid body held to the tool | the object **falls for real** and stops where it lands | check the task with real positions |
| `contact` | *(planned)* the tool holds by friction and may slip | | study the grasp itself |

```yaml
scenario:
  physics:
    fidelity: abstract        # every object
    overrides:
      red_cube: rigid         # except this one
```

Keep the scenario at `abstract` and add a `rigid` case to the experiment, as above: the task is judged at both levels and the report says which. Details: [Physics fidelity](doc/reference/04-scenario-file.md#-physics-fidelity).

Perception works the same way: a test of a plan may give the robot the true pose of the cube instead of running a detector. The scenario chooses per object, and **the report says it**:

| Level | Where the robot's belief comes from | Use it to |
|-------|-------------------------------------|-----------|
| `sensed` (default) | the detectors, on the camera images | test the whole chain |
| `noisy_truth` | the true pose, with noise, delay and misses | test the robustness, without a detector |
| `truth` | the true pose | skip perception, test the plan |

```yaml
scenario:
  perception:
    fidelity: sensed
    overrides: { red_cube: truth }   # a mock of the detector, for this cube only
```

Skills still read only their beliefs, and the planner counts an effect as done only when the beliefs show it. Details: [Truth, description and belief](doc/concepts/02-worlds-scenarios-experiments.md#-truth-description-and-belief).

---

## 🚀 How to compile and install RobotIK?

RobotIK does not use CMake but plain makefile using my [Makefile helper](https://github.com/Lecrapouille/MyMakefile) added as git submodule. No need to pass -jX to make command it's automatically added.

Here is the fastest way to compile. For more information read [this document](doc/tutorials/01-getting-started.md).

```bash
git clone https://github.com/Lecrapouille/RobotIK --recurse-submodules
cd RobotIK

make forge
make
```

If succeeded, you can run applications:

```bash

# Tutorials and Demos menus: every plugin and its scenarios
./build/linux-gcc-debug/bin/robotik-sim

./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/PickAndPlace/scenarios/pick_and_place.scenario.yaml

./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/Painter/experiments/painter.experiment.yaml --report painting.json

./build/linux-gcc-debug/bin/robotik-demo-pick-and-place-rl --policy converged --envs 16 --threads 8 --episodes 32
```

Optionally, you can install RobotIK on your system:

```bash
sudo make install
```

You can also [open the simulator in a browser](https://lecrapouille.github.io/Robotik/robotik-sim.html) with WebGL 2. The browser version has no MicroDuck, no HumanoidWalk and no language models; see [the browser version](doc/tutorials/01-getting-started.md#-the-browser-version) for its limits and build instructions. The same sources also build for [ExaequOS](https://www.exaequos.com).

Run `make check` to build and run the tests. Then follow the **HelloWorld** tutorial in [Your first plugin](doc/tutorials/04-your-first-plugin.md).

---

## 📚 Documentation

Start with the [tutorials](doc/tutorials/README.md). If robotics is new to you, read [Robotics in ten minutes](doc/concepts/01-robotics-in-ten-minutes.md) first. The documentation map, with suggested reading paths, is in [doc/README.md](doc/README.md).

| Folder | Kind | Pages |
|--------|------|-------|
| 🎓 [Tutorials](doc/tutorials/README.md) | learn by doing, in order | getting started, four programs, a cube in a box, your first plugin, move the arm, a skill and a behavior tree, your own plugin, a planned pick and place, see and grasp, find the bottleneck of a cell, a robot that talks, a real camera, a robot that reasons |
| 🧭 [Guides](doc/guides/README.md) | the steps of one task | design a scenario, mount a tool, measure and check the moves of an arm, size the motors of an arm, share 3D models, show a simulation in a window, run a mission without the simulator, compile a robot into its program, write a skill, write tree nodes, recover from a fault, install the Pollen MicroDuck simulator, reinforcement learning, write a good demo |
| 💡 [Concepts](doc/concepts/README.md) | why it works this way | robotics in ten minutes, worlds and scenarios, tools and frames, the teach pendant, waypoints and trajectories, joint and linear moves, skills and behavior trees, the PDDL planner, talking to the robot, perceiving people, cells and factories, simulated and real sensors, roles, which piece for which job |
| 🏗 [Architecture](doc/architecture/README.md) | how RobotIK is built inside | the big picture, layers, one step, time, the robot, what a skill sees, backends, resources, skill runs, truth and belief, who owns which state, hosts and plugins, fast data, the real-time core, source layout, how a mission decides |
| 📖 [Reference](doc/reference/README.md) | one fact at a time | the files of a plugin in order: plugin, world, asset packs, scenario, behavior tree, planner, story, experiment, factory, another simulator; the API, the glossary |
| 🎬 [Case studies](doc/case-studies/README.md) | one demo from end to end | HelloWorld, pick and place, painter, line follower, RL, fly brain, humanoid walk, dual arm, micro duck, tidy room, reception |

---

## 📖 The story of RobotIK

RobotIK started as a small project to learn **inverse kinematics** (the **IK** of the name: the joint angles that bring a tool to a target) while I prepared to apply to a robotics company. It grew into a full stack from problems I met at work: layers that fit together from control to planning, testing robot behavior, and understanding failures.

I wanted a tool that brought these parts together:

- 🐢 With **ROS**, I could use Gazebo and RViz, but I also had to learn and manage middleware, nodes, launch files and message types.
- 🚗 In **autonomous car simulators**, standards such as [OpenSCENARIO](https://www.asam.net/standards/detail/openscenario/) describe a situation, run it and judge the result. I wanted the same for robot missions.
- 🕸️ In my professional robotics projects, I found it difficult to debug the planner, behavior tree, skills and shared resources together. Each had its own tools, logs and clock.

---

## 🧱 What is RobotIK built on?

RobotIK does not write again physics, kinematics or 3D drawing: it connects existing libraries behind one API, and your plugin sees only RobotIK.

![Your plugin uses RobotIK: scenarios, skills, planner, behavior trees, perception and tests. RobotIK uses MuJoCo for physics, Pinocchio for kinematics, Kairos and BlackThorn for the planner and the behavior trees, and Compages for the 3D world and the display.](doc/concepts/images/robotik-connects.svg)

The [library map](doc/architecture/02-the-layers.md) shows which parts your program needs. RobotIK uses the following libraries. The license of each is in brackets.

- 🦾 [MuJoCo](https://github.com/google-deepmind/mujoco) (Apache-2.0) simulates physics.
- 📐 [Pinocchio](https://github.com/stack-of-tasks/pinocchio) (BSD-2-Clause) computes robot kinematics.
- 🧭 [Kairos](https://github.com/PlanSys2/kairos) (Apache-2.0) finds plans from PDDL goals.
- 📈 [Ruckig](https://github.com/pantor/ruckig) (MIT) computes the speed of a move under the speed, acceleration and jerk limits of each joint.
- 💬 [cpp-httplib](https://github.com/yhirose/cpp-httplib) (MIT, with OpenSSL under Apache-2.0) talks to the language models of the dialog (Ollama, OpenAI, Claude), in the optional library `robotik-llm-http` of the hosts.
- 🧠 [SWI-Prolog](https://www.swi-prolog.org/) (BSD-2-Clause) computes the [rules](doc/concepts/08-pddl-planner.md#-rules-what-follows-from-what-the-robot-knows) of a scenario, in the optional library `robotik-prolog` of the hosts, built when it is installed.

I also develop libraries that support RobotIK or explore future additions. They are under GPL-3.0, as RobotIK:

- 🧱 [Compages](https://github.com/Lecrapouille/Compages) has three layers. **World** holds the simulated world and works without a window in tests. **Renderer** draws the scene, including live textures such as the painter's canvas. **GPU** provides the graphics API used by Renderer.
- 🌳 [BlackThorn](https://github.com/Lecrapouille/BlackThorn) is my behavior tree library, faster than the [mainstream one](https://www.behaviortree.dev/). It drives missions, and its Oakular editor shows the trees as they run.
- 🕸️ [TimedPetriNetEditor](https://github.com/Lecrapouille/TimedPetriNetEditor) explores Petri nets for concurrent processes and GRAFCET as an alternative to behavior trees for industrial robotic cells. It also supports production flow analysis, including critical circuits. Integration with RobotIK is still in progress.

Smaller libraries do one job each:
- [Eigen](https://eigen.tuxfamily.org) (MPL-2.0) and -[units](https://github.com/nholthaus/units) (MIT) for the maths and the physical units,
- [EnTT](https://github.com/skypjack/entt) (MIT) for the 3D world of Compages,
- [rapidyaml](https://github.com/biojppm/rapidyaml) (MIT), [nlohmann/json](https://github.com/nlohmann/json) (MIT), [pugixml](https://github.com/zeux/pugixml) (MIT) and [urdfdom](https://github.com/ros/urdfdom) (BSD-3-Clause) to read the files,
- [Boost](https://www.boost.org) (BSL-1.0) for Pinocchio,
- [Dear ImGui](https://github.com/ocornut/imgui) and [ImPlot](https://github.com/epezent/implot) (MIT) for the simulator.

The demos add their own (ONNX Runtime, OpenCV), listed in their `plugin.yaml` ([Plugins](doc/reference/01-plugin.md)).

---

## 📝 License

RobotIK is dual-licensed: GNU GPL v3 or later, or a commercial license for those who cannot use the GPL. See [LICENSING.md](LICENSING.md).
