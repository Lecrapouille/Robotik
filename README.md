![RobotIK](doc/logos/RobotIK.png)

# 🤖 RobotIK

**RobotIK unifies a robot's software stack in one C++ library, spanning motor control up to language models. Write the mission once; scenarios take care of the rest: 3D preview, continous integration, reinforcement learning, third-party simulators, and on your the real robot.**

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

Other tools also give one of these layers. What RobotIK adds is the **scenario layer** over the whole stack: a YAML file says what happens to the robot (a camera breaks, a cube moves, a person talks) and what counts as success. The same scenario runs in the RobotIK simulator, headless in CI, as a reinforcement learning environment, or [in another simulator](doc/reference/external-simulator.md) that computes the physics while RobotIK runs the mission and judges it.

> [!IMPORTANT]
> **Project status** — The API is still in gestation and changes frequently. Missions run in simulation or with test drivers. Drivers for physical motors and a ROS 2 bridge are the next steps.

## 👶 New to robotic ?

If you are discovering the world or robotic, please read these documents first:

| 🎓 New to robotics? | 🚀 Ready to start? |
|:-------------------:|:------------------:|
| [Robotics in ten minutes](doc/concepts/01-robotics-in-ten-minutes.md) | [The first tutorial](doc/tutorials/01-getting-started.md) |

---

## 🤔 What is RobotIK for?

How do you know a robot still does its job after you change the code? An arm picks up a red cube and drops it into a box. To make it a test, give it 30 seconds, require an empty gripper at the end and no collision during the run.

Now [turn the wrist camera off](demos/PickAndPlace/scenarios/pick_and_place_faults.scenario.yaml) for the first second. Does the arm wait for a fresh observation or move without one? Pause in the 3D simulator at the first failed attempt, run the same test without a window after every commit, or drive it from Python through the C API: all use the same decision and control code. The 3D view is a library of its own (`librobotik-viewer`, the only one with OpenGL), so the tests and the robot never link it.

![The 3D simulator draws the simulated world with librobotik-viewer. Automated tests run it without a window. Python programs reach it through the C API robotik-c. A standalone program uses the same decision and control code with a test driver. Physical motor drivers are planned.](doc/architecture/images/robotik-backends.svg)

The simulator knows where the cube is; the robot knows only what its sensors tell it. Comparing the two tells a missed detection from a failed grasp ([The big picture](doc/architecture/01-the-big-picture.md)).

The blue parts exist only in simulation. The green parts are the robot software: decisions and control, the same code in the simulator and, with a motor driver, on a real robot.

## 🔁 What can you reuse?

A **mission** is the job of the robot. Its actions, the **skills**, are in C++. The **world** file lists the robot and the objects; the **scenario** file says what happens and how to judge the result.

![A world file, a scenario and C++ skills let you watch a mission in 3D, test it automatically or train a robot. Running it on hardware is planned.](doc/images/mission-four-ways.svg)

You do not have to start with YAML. Each layer works without the layers above it; use the lowest one you need ([Four small programs](doc/tutorials/02-three-programs.md)):

| You have… | You get | Entry point | Library |
|-----------|---------|-------------|---------|
| a URDF | one robot, its joints, sensors and physics, in three lines | `robotik::StandaloneRobot::open` | simulation (rt for the robot alone) |
| robots and objects | robots and objects in one physics, and the true state of the world | `robotik::StandaloneCell::open` | simulation |
| robots and a job | skills, a behavior tree or a PDDL plan, beliefs; on real robots too | `robotik::Mission` on a `robotik::RobotTeam`, or `robotik::StandaloneMission::open` in a simulation | core |
| YAML files and a plugin | scenarios, experiments, assertions, reports, the simulator | `robotik::Simulation` | simulation |

A program that drives motors links `librobotik-rt` alone, without MuJoCo nor the 3D world ([The layers](doc/architecture/02-the-layers.md)).

## 🧭 How does the robot decide what to do?

"Put the red cube in the box" says what you want, not how to find the cube nor what to do if the grasp fails. Write the steps yourself, or give a goal and let the planner choose them. A behavior tree says when to try again or stop. With dialog enabled, a language model turns a request in everyday words into a goal.

![A person or a scenario gives a goal. A planner chooses actions, a behavior tree handles failures and skills send commands to the robot.](doc/images/decision-layers.svg)

Other examples: [a reception robot that greets visitors](demos/Reception), [two arms](demos/DualArm) where one holds a tray while the other drills it.

## 🦾 From simulation to the robot

The control loop of a robot must finish in a fixed time at every period, often one millisecond (**hard real time**). RobotIK is written for this even while it runs mostly in simulation. The robot code, `librobotik-rt`, has no physics engine, 3D world nor YAML reader. A robot is configured, prepared, then activated: memory is reserved before it moves, and a step then allocates nothing, takes no lock and throws no exception. A lost link is a status ([The real-time core](doc/architecture/14-the-real-time-core.md)).

The build checks these rules:

| Command | Checks |
|---------|--------|
| `make rt-witness` | A motor program links `librobotik-rt` alone and allocates no memory in 1000 steps, also when the link to the motors is lost. |
| `make check-no-exceptions` | `librobotik-rt` compiles with `-fno-exceptions`. Three files still wait: the URDF reader and the calls to Pinocchio and Ruckig. |
| `make check-layers` | No file of the robot code includes the simulation. |
| `--no-undefined` (link) | No library calls a function of a library above it. |

A mission already runs on a team of robots without the simulator, with a test driver ([Run a mission without the simulator](doc/guides/run-a-mission-without-the-simulator.md)).

- Done: behavior trees, PDDL planning with replanning, skills with resources and priorities, fault injection, assertions, experiments, reinforcement learning environments, dialog with a language model, GRAFCET controllers with the cycle time of a cell (`--check`, `--flowshop`).
- In progress: a hardware driver, a real-time thread for the motors apart from the decisions ([ROADMAP-TEMPS-REEL.md](ROADMAP-TEMPS-REEL.md)), Prolog to query the world.

## 🔗 Other simulators

With the [external simulator protocol](doc/reference/external-simulator.md), another simulator computes the motion and RobotIK runs the mission and checks the result:

- **MicroDuck** — RobotIK [controls Pollen Robotics' MicroDuck simulator](demos/MicroDuck/README.md#-control-the-official-pollen-simulator): steer the duck from a panel, or run a test that checks it walks forward.
- **Mirokaï** — RobotIK drove scenarios for Enchanted Tools' Gazebo simulator of Mirokaï through [PyRobotIK](https://github.com/Lecrapouille/PyRobotik), its Python client.
- **ROS 2** — a bridge is planned, so that ROS simulators and drivers can be used with RobotIK scenarios.

## 🤖 Real robots

In gestation! Contributions are welcome for running RobotIK on real robots such as [MicroDuck](https://github.com/pollen-robotics/microduck), [SO-ARM101](https://github.com/TheRobotStudio/SO-ARM100) and [Roboparty](https://github.com/Roboparty).

---

## ✨ How does RobotIK compare with other tools?

| | 🤖 RobotIK | ROS 2 + Gazebo / RViz | SkiROS2 | MuJoCo or PyBullet scripts |
|---|---|---|---|---|
| What you install | C++ libraries, plain `make` | ROS 2 distribution, middleware | ROS 2 + SkiROS2 | a Python package |
| Mission as a test | ✅ scenario with assertions, PASS/FAIL, JSON report | by hand (launch tests) | by hand | by hand |
| Scenario file (world, faults, variants, seeds) | ✅ world / scenario / experiment YAML | world files, no scenario standard | world model, no scenario file | your script |
| Skills with resources, priorities, preemption | ✅ `SkillScheduler` | by hand | ✅ | ❌ |
| Behavior tree and PDDL planner | ✅ both, with replanning | Nav2 BT, PlanSys2 (separate) | ✅ | ❌ |
| One window to debug tree, plan, skills, resources, beliefs | ✅ the simulator workspaces | several tools | partly | ❌ |
| Belief vs ground truth | ✅ skills see beliefs, assertions see truth | by convention | world model | ❌ |
| Fault injection | ✅ in the scenario file | by hand | by hand | by hand |
| Headless and parallel (CI, RL) | ✅ same scenario, N environments | heavy | heavy | ✅ |
| Distributed robots, ROS ecosystem | ❌ not the goal (ROS 2 bridge planned) | ✅ | ✅ | ❌ |

SkiROS2 is a skill platform for distributed robots in ROS, with a semantic world model. RobotIK is a C++ stack without middleware, from the joint loop to the mission, where every mission can be tested by scenarios. If you live in ROS 2, SkiROS2 fits well; if you want a self-contained program you can test in CI, RobotIK does.

What RobotIK does not do yet: drive physical motors, run on another OS than Linux, simulate grasps by friction (`contact` fidelity), or connect to ROS.

[Explore the demos](doc/case-studies/README.md) to see how the same tools apply to a mobile robot, a pair of arms or a walking humanoid.

---

## 👀 What a RobotIK plugin looks like

A **plugin** is the package of one robot project: a folder with its C++ skills (built into a shared library), its world and scenario files, and a `plugin.yaml` manifest that lists them. RobotIK itself knows no robot task. The simulator and `robotik-run` find the built plugins, load their library and show their scenarios in the menus. Every demo is a plugin, and so is your own project ([Plugins](doc/reference/plugin.md), [Your first plugin](doc/tutorials/04-your-first-plugin.md)).

Take the [PickAndPlace demo](demos/PickAndPlace): a camera on the wrist locates a cube and a suction cup picks it up.

```text
📦 demos/PickAndPlace/
┣ 📄 plugin.yaml     ⬅️ the name of the plugin and the list of its scenarios
┣ 📂 worlds/         ⬅️ what exists
┣ 📂 src/            ⬅️ the skills, in C++
┣ 📂 scenarios/      ⬅️ what happens and what is checked (+ the behavior tree)
┗ 📂 experiments/    ⬅️ the variants to compare
```

The sections below follow the diagram from top to bottom. Paths start at the folder of `plugin.yaml`. A scenario names its world and its optional files; a world takes its robots from an asset pack shared by plugins ([Worlds, scenarios and experiments](doc/concepts/02-worlds-scenarios-experiments.md)).

![plugin.yaml, an experiment and a factory name scenarios. A scenario names its world and optional files: behavior tree, PDDL domain, story, dialog script, trajectories, GRAFCET. A world takes its robots from an asset pack: a robot file and a URDF.](doc/images/plugin-files.svg)

### 📄 1. plugin.yaml: the list of scenarios

The manifest names the plugin, its C++ library, the asset packs it uses and the scenarios it offers in the menus:

```yaml
# plugin.yaml (excerpt)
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

### 🎬 2. The scenario: what happens, and what is checked

The scenario names its world and its behavior tree, then adds the faults and **the assertions that decide whether the mission succeeded**. Here, the camera breaks at 0 s, comes back at 1 s, and breaks for good at 3 s:

```yaml
# scenarios/pick_and_place_faults.scenario.yaml (excerpt)
scenario:
  id: pick_and_place_faults
  world: worlds/pick_place_cell.world.yaml
  seed: 7
  controller:
    behavior_tree: scenarios/pick_and_place.bt.yaml
  perception: { blind: truth }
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

### 🌍 3. The world: what exists

The [world file](demos/PickAndPlace/worlds/pick_place_cell.world.yaml) puts the cube on the table. The `use` line loads the arm and its camera from an asset pack. The two ranges let the starting position vary by 2 cm in each direction.

```yaml
# worlds/pick_place_cell.world.yaml (excerpt)
world:
  id: pick_place_cell
  entities:
    - id: robot
      use: robotik.robots.generic.arm6.arm_6axis_camera
    # Tool definitions omitted.
    - id: red_cube
      type: prop
      kind: cube
      shape: { type: box, size: [0.04, 0.04, 0.04] }
      color: [0.9, 0.1, 0.1]
      mass: 0.05
      pose: { position: [0.40, 0.20, 0.02] }
      randomize: { x: [-0.02, 0.02], y: [-0.02, 0.02] }
```

### 🌳 4. The controller: in which order

The `controller:` of a scenario says who chooses the next skill. It takes one of these, at most (without one, the C++ logic of the plugin drives the robot):

| `controller:` | File | Use it when |
|---------------|------|-------------|
| `behavior_tree` | `x.bt.yaml` | you write the steps and the recovery yourself |
| `planner` | a goal and `x.domain.pddl` | you give a goal and let the planner choose the steps |
| `grafcet` | `x.grafcet.json` | an industrial cell with fixed steps and a cycle time to check |

A `story` (people who move and talk, `x.story.yaml`) and a `dialog` (a language model, `x.dialog_script.yaml` offline) are not controllers: they add to any of them.

Here, a behavior tree. It only uses the names of the skills. It says the order, and what to do when a step fails:

```yaml
# scenarios/pick_and_place.bt.yaml (excerpt)
- UntilSuccess:
    attempts: 1000
    child:
      - Action:
          name: Detect(red_cube)
- Action:
    name: Approach(red_cube)
- Action:
    name: Reach(red_cube)
- Action:
    name: Grasp(red_cube)
```

A scenario can specify a **goal**, such as "the cube must be inside the box". The PDDL planner chooses the actions, and the executor turns the plan into a behavior tree. If a step fails, the planner plans again ([The PDDL planner](doc/concepts/05-pddl-planner.md)).

#### 💬 The dialog script: from a request to a goal

The [PickAndPlace dialog](demos/PickAndPlace/scenarios/pick_and_place_chat.scenario.yaml) starts with a request to put a cube in the bin. The robot asks which cube. When the person chooses red, the mission has enough information to request `(in red_cube box)`.

The language model picks one of the requests the program accepts and fills in its details; RobotIK checks them before the planner starts. The demo uses a [scripted model](demos/PickAndPlace/scenarios/pick_and_place_chat.dialog_script.yaml) to replay the conversation offline; the desktop hosts can [connect to a real model](doc/concepts/11-talking-to-the-robot.md).

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/PickAndPlace/scenarios/pick_and_place_chat.scenario.yaml --trace
```

### 🔧 5. The skills (C++): what the controller calls

A skill performs one action. Each time it runs, it reports whether it is still working, has succeeded or has failed. The [grasp skill](demos/PickAndPlace/src/PickPlaceSkills.cpp) turns on the vacuum and waits for the cup to hold something.

```cpp
Status GraspSkill::tick(RobotContext& p_context, robotik::Seconds p_dt)
{
    VacuumGripper* gripper = findGripper(p_context.robot, m_gripper);
    gripper->setSuction(true);                  // turn on the vacuum

    // Success when the vacuum holds: the cup took the object it was sent to.
    if (gripper->isHolding())
    {
        gripper->setLabel(m_object);
        return Status::SUCCESS;
    }
    ...                                         // RUNNING, or FAILURE after a timeout
}
```

A skill sees only the robot and what the robot **believes** (`RobotContext`), never the true position of the cube: this is why it can run on a real robot. The cup senses suction, not which object it holds, so the skill writes the label. The test reads the true world to check which cube landed in the box.

When the run starts, the [plugin](demos/PickAndPlace/src/PickPlaceLogic.cpp) registers each skill with a name, the **resources** it needs (the arm, the gripper, the camera) and its conditions:

```cpp
robotik::SkillSpec grasp = describe("Grasp(" + name + ")", gripper);  // name, resources, priority
grasp.preconditions.push_back({ "gripper is empty", ... });
skills.add<robotik::GraspSkill>(std::move(grasp), name);              // the skill "Grasp(red_cube)"
```

The **skill scheduler** then makes sure that two skills never use the same arm at the same time, and stops a skill whose camera breaks.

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

The arm finished in 9.05 s of simulated time, the five checks passed, exit code 0. Here `blind: truth` gives the cube's position while the camera works, without images: it tests the outage, not the detector ([See and grasp](doc/tutorials/09-see-and-grasp.md) does).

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

`--report results.json` writes every run and every metric, to compare strategies or follow a regression.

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

Keep the scenario at `abstract` and add a `rigid` case to the experiment, as above: the task is judged at both levels and the report says which. Details: [Physics fidelity](doc/reference/scenario-file.md#-physics-fidelity).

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

Linux only, plain `make` (no CMake). macOS is not supported: the simulator needs a newer OpenGL version than the 4.1 available on macOS.

```bash
git clone https://github.com/Lecrapouille/RobotIK --recurse-submodules
cd RobotIK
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
| 🎓 [Tutorials](doc/tutorials/README.md) | learn by doing, in order | getting started, four programs, a cube in a box, your first plugin, move the arm, a skill and a behavior tree, your own plugin, a planned pick and place, see and grasp, find the bottleneck of a cell, a robot that talks, a real camera |
| 🧭 [Guides](doc/guides/README.md) | the steps of one task | mount a tool, measure and check the moves of an arm, size the motors of an arm, share 3D models, show a simulation in a window, run a mission without the simulator, write a skill, write tree nodes, recover from a fault, install the Pollen MicroDuck simulator, reinforcement learning, write a good demo |
| 💡 [Concepts](doc/concepts/README.md) | why it works this way | robotics in ten minutes, worlds and scenarios, tools and frames, skills and behavior trees, the PDDL planner, the teach pendant, waypoints and trajectories, joint and linear moves, perceiving people, cells and factories, talking to the robot |
| 🏗 [Architecture](doc/architecture/README.md) | how RobotIK is built inside | the big picture, layers, one step, time, the robot, what a skill sees, backends, resources, skill runs, truth and belief, who owns which state, hosts and plugins, fast data, the real-time core, source layout |
| 📖 [Reference](doc/reference/README.md) | one fact at a time | world, scenario, story, experiment and factory files, plugins, the planner, the API, the glossary |
| 🎬 [Case studies](doc/case-studies/README.md) | one demo from end to end | HelloWorld, pick and place, painter, line follower, RL, fly brain, humanoid walk, dual arm, micro duck |

The libraries RobotIK is built on have their own documentation, written the same way: [Compages](https://github.com/Lecrapouille/Compages#-documentation) and [BlackThorn](https://github.com/Lecrapouille/BlackThorn/blob/master/doc/README.md).

🤖 Coding agents: [AGENTS.md](AGENTS.md) maps each task to a skill of `.claude/skills/`. Compages and BlackThorn have their own `AGENTS.md` and skills.

---

## 📖 The story of RobotIK

RobotIK started as a small project to learn **inverse kinematics** (the **IK** of the name: the joint angles that bring a tool to a target) while I prepared to apply to a robotics company. It grew into a full stack from problems I met at work: layers that fit together from control to planning, testing robot behavior, and understanding failures.

I wanted a tool that brought these parts together:

- 🐢 With **ROS**, I could use Gazebo and RViz, but I also had to learn and manage middleware, nodes, launch files and message types.
- 🚗 In **autonomous car simulators**, standards such as [OpenSCENARIO](https://www.asam.net/standards/detail/openscenario/) describe a situation, run it and judge the result. I wanted the same for robot missions.
- 🕸️ In my professional robotics projects, I found it difficult to debug the planner, behavior tree, skills and shared resources together. Each had its own tools, logs and clock.

---

## 🧱 What is RobotIK built on?

The [library map](doc/architecture/02-the-layers.md) shows which parts your program needs. RobotIK uses the following libraries. The license of each is in brackets.

- 🦾 [MuJoCo](https://github.com/google-deepmind/mujoco) (Apache-2.0) simulates physics.
- 📐 [Pinocchio](https://github.com/stack-of-tasks/pinocchio) (BSD-2-Clause) computes robot kinematics.
- 🧭 [Kairos](https://github.com/PlanSys2/kairos) (Apache-2.0) finds plans from PDDL goals.
- 📈 [Ruckig](https://github.com/pantor/ruckig) (MIT) computes the speed of a move under the speed, acceleration and jerk limits of each joint.
- 💬 [cpp-httplib](https://github.com/yhirose/cpp-httplib) (MIT, with OpenSSL under Apache-2.0) talks to the language models of the dialog (Ollama, OpenAI, Claude), in the optional library `robotik-llm-http` of the hosts.
- 🧠 [SWI-Prolog](https://www.swi-prolog.org/) (BSD-2-Clause) is planned for logic queries; integration is still in progress.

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

The demos add their own (ONNX Runtime, OpenCV), listed in their `plugin.yaml` ([Plugins](doc/reference/plugin.md)).

---

## 📝 License

RobotIK is dual-licensed: GNU GPL v3 or later, or a commercial license for those who cannot use the GPL. See [LICENSING.md](LICENSING.md).
