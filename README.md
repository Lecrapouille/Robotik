![RobotIK](doc/logos/RobotIK.png)

# 🤖 RobotIK

**Write a robot mission once. Watch it run in 3D, test it automatically, or use it to train a robot.**

RobotIK is a C++ framework for designing and testing robot behavior. You can follow each decision, see what the robot sensed and find out why a task failed.

[Try the simulator in your browser](https://lecrapouille.github.io/Robotik/robotik-sim.html) and start with **PickAndPlace**. The online version omits **MicroDuck**, the **HumanoidWalk** demo and connections to **large language models (LLMs)**. For these features, use the [Linux desktop version](doc/tutorials/01-getting-started.md).

[Learn the basics of robotics](doc/concepts/01-robotics-in-ten-minutes.md) · [Follow the first tutorial](doc/tutorials/01-getting-started.md)

> **Project status** — The API is evolving. Support for physical robots is planned. So far, all robot missions have run in simulation or with test drivers.

---

## 🤔 What is RobotIK for?

How do you know a robot will still do its job after you change the code? A mobile robot might lose sight of a line. Two arms might try to use the same tool. You can reproduce these situations in RobotIK and check how the robots respond.

Take a simple demonstration. An arm picks up a red cube and drops it into a box. To turn it into a repeatable test, give the arm 30 seconds to put the cube in the box. Require the gripper to be empty at the end and check for collisions throughout the run.

Now [turn the wrist camera off](demos/PickAndPlace/scenarios/pick_and_place_faults.scenario.yaml) for the first second. Does the arm wait for a fresh observation or try to move without one?

In the 3D simulator, pause at the first failed attempt and inspect the robot's decisions. Run the same test without a window after every change. Both use the same code to decide what to do and control the arm.

![The 3D simulator and automated tests share the same simulated world. A standalone program can use the same decision and control code with a test driver. Physical motor drivers are planned.](doc/architecture/images/robotik-backends.svg)

The simulator knows where the cube is. The robot has to work with what its sensors tell it. Comparing the two helps you tell a missed detection from a failed grasp. The [architecture overview](doc/architecture/01-the-big-picture.md) follows this example through a complete run.

## 🔁 What can you reuse?

A **mission** is the job you give the robot. You write the actions it can perform, called **skills**, in C++. Two YAML files describe a simulation. The **world** lists the robot and the objects around it. The **scenario** says what happens and how to judge the result.

![A world file, a scenario and C++ skills let you watch a mission in 3D, test it automatically or train a robot. Running it on hardware is planned.](doc/images/mission-four-ways.svg)

Once the arm works in 3D, run the same scenario after each commit in continuous integration (CI). For reinforcement learning, let the robot repeat the task with the cube in a different place each time.

You do not have to start with YAML files. RobotIK is cut in layers, and each layer works without the layers above it. A program uses the lowest layer that meets its needs ([Four small programs](doc/tutorials/02-three-programs.md) shows one per row):

| You have… | You get | Entry point | Library |
|-----------|---------|-------------|---------|
| a URDF | one robot, its joints, sensors and physics, in three lines | `robotik::StandaloneRobot::open` | simulation (rt for the robot alone) |
| robots and objects | robots and objects in one physics, and the true state of the world | `robotik::StandaloneCell::open` | simulation |
| robots and a job | skills, a behavior tree or a PDDL plan, beliefs; on real robots too | `robotik::Mission` on a `robotik::RobotTeam`, or `robotik::StandaloneMission::open` in a simulation | core |
| YAML files and a plugin | scenarios, experiments, assertions, reports, the simulator | `robotik::Simulation` | simulation |

The three libraries (`librobotik-rt`, `librobotik-core`, `librobotik-simulation`) follow the same order: a program that drives motors links `librobotik-rt` alone, without MuJoCo or the 3D world ([The layers](doc/architecture/02-the-layers.md)).

## 🧭 How does the robot decide what to do?

“Put the red cube in the box” tells the robot what you want. It leaves out how to find the cube, when to turn on the suction cup and what to do if the grasp fails.

You can write the steps yourself or give the robot a goal and let a planner choose them. A behavior tree describes when to try again or stop. If you enable dialog, a large language model (LLM) helps interpret requests in everyday language.

![A person or a scenario gives a goal. A planner chooses actions, a behavior tree handles failures and skills send commands to the robot.](doc/images/decision-layers.svg)

You can also [teach a reception robot to greet visitors](demos/Reception) or [coordinate two arms](demos/DualArm) so one holds a tray while the other drills it.

## 🦾 Hardware targets

RobotIK aims to provide the software stack that runs on board a robot, from deciding what to do next to controlling each joint. The goal is to test a task in simulation and then run the same code on the robot.

On a robot, the control loop must finish in a fixed time at every period, often one millisecond: this is **hard real time**. A late step can make a motor jerk or a safety stop come too late. RobotIK is written for this target, even while it runs mostly in simulation. The robot code is in its own library, `librobotik-rt`, with no physics engine, no 3D world and no YAML reader. A robot goes through stages (configure, prepare, activate), so the memory of the control loop is reserved before the robot moves. After that, a step of the loop allocates no memory, takes no lock and throws no exception. A driver reports a lost link as a status, not as an exception ([The real-time core](doc/architecture/14-the-real-time-core.md)).

The build checks these rules at each change:

| Command | Checks |
|---------|--------|
| `make rt-witness` | A motor program links `librobotik-rt` alone and allocates no memory in 1000 steps, also when the link to the motors is lost. |
| `make check-no-exceptions` | Every source file and public header of `librobotik-rt` compiles with `-fno-exceptions`, the usual setting of a real-time program. Three files still wait: the URDF reader and the calls to Pinocchio and Ruckig. |
| `make check-layers` | No file of the robot code includes the simulation. |
| `--no-undefined` (link) | No library calls a function of a library above it. |

A mission runs on a team of robots without the simulator, with a test driver ([Run a mission without the simulator](doc/guides/run-a-mission-without-the-simulator.md)). The next steps are a hardware driver for physical sensors and motors, and a real-time thread for the motors, apart from the decisions ([ROADMAP-TEMPS-REEL.md](ROADMAP-TEMPS-REEL.md)).

What else works and what is in progress:

- Done: behavior trees, PDDL planning with replanning, skills with resources and priorities, fault injection, assertions, experiments, reinforcement learning environments, a dialog where a language model fills a request and never drives the motors, GRAFCET controllers with the cycle time of a cell (`--check`, `--flowshop`).
- In progress: a hardware driver, a real-time thread for the motors apart from the decisions, Prolog to query the world.

RobotIK already works with simulators outside its own 3D environment. In both examples, the other simulator computes the motion and RobotIK checks the result.

- **MicroDuck** — RobotIK can [control Pollen Robotics' MicroDuck simulator](demos/MicroDuck/README.md#-control-the-official-pollen-simulator). You can steer the duck from a panel or run a test that checks whether it walks forward.
- **Mirokaï** — We successfully connected RobotIK to Enchanted Tools' Gazebo simulator for Mirokaï using [PyRobotIK](https://github.com/Lecrapouille/PyRobotik), the Python client for RobotIK's [external simulator protocol](doc/reference/external-simulator.md).

Contributions are welcome for [MicroDuck](https://github.com/pollen-robotics/microduck), [SO-ARM101](https://github.com/TheRobotStudio/SO-ARM100) and [Roboparty](https://github.com/Roboparty).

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
| Distributed robots, ROS ecosystem | ❌ not the goal | ✅ | ✅ | ❌ |

SkiROS2 is a robot control platform for distributed systems in the ROS ecosystem, with a semantic world model. RobotIK is a C++ library without middleware, centered on **simulation, tests and debugging**, with the same mission running in a simulator and, later, on hardware. If you live in ROS 2, SkiROS2 is a great fit; if you want a self-contained program you can test in CI, RobotIK is.

[Explore the demos](doc/case-studies/README.md) to see how the same tools apply to a mobile robot, a pair of arms or a walking humanoid.

---

## 🧱 What is RobotIK built on?

The [library map](doc/architecture/02-the-layers.md) shows which parts your program needs. RobotIK uses the following libraries. The license of each is in brackets.

- 🦾 [MuJoCo](https://github.com/google-deepmind/mujoco) (Apache-2.0) simulates physics.
- 📐 [Pinocchio](https://github.com/stack-of-tasks/pinocchio) (BSD-2-Clause) computes robot kinematics.
- 🧭 [Kairos](https://github.com/PlanSys2/kairos) (Apache-2.0) finds plans from PDDL goals.
- 📈 [Ruckig](https://github.com/pantor/ruckig) (MIT) computes the speed of a move under the speed, acceleration and jerk limits of each joint.
- 💬 [cpp-httplib](https://github.com/yhirose/cpp-httplib) (MIT, with OpenSSL under Apache-2.0) talks to the language models of the dialog (Ollama, OpenAI, Claude), in the optional library `robotik-llm-http` of the hosts.
- 🧠 [SWI-Prolog](https://www.swi-prolog.org/) (BSD-2-Clause) is planned for logic queries; integration is still in progress.

Smaller libraries do one job each: [Eigen](https://eigen.tuxfamily.org) (MPL-2.0) and [units](https://github.com/nholthaus/units) (MIT) for the maths and the physical units, [EnTT](https://github.com/skypjack/entt) (MIT) for the 3D world of Compages, [rapidyaml](https://github.com/biojppm/rapidyaml) (MIT), [nlohmann/json](https://github.com/nlohmann/json) (MIT), [pugixml](https://github.com/zeux/pugixml) (MIT) and [urdfdom](https://github.com/ros/urdfdom) (BSD-3-Clause) to read the files, [Boost](https://www.boost.org) (BSL-1.0) for Pinocchio, and [Dear ImGui](https://github.com/ocornut/imgui) and [ImPlot](https://github.com/epezent/implot) (MIT) for the simulator. The demos add their own (ONNX Runtime, OpenCV), listed in their `plugin.yaml` ([Plugins](doc/reference/plugin.md)).

I also develop libraries that support RobotIK or explore future additions. They are under GPL-3.0, as RobotIK:

- 🧱 [Compages](https://github.com/Lecrapouille/Compages) has three layers. **World** holds the simulated world and works without a window in tests. **Renderer** draws the scene, including live textures such as the painter's canvas. **GPU** provides the graphics API used by Renderer.
- 🌳 [BlackThorn](https://github.com/Lecrapouille/BlackThorn) is my behavior tree library faster than the [mainstream lib](https://www.behaviortree.dev/). It drives missions, and its Oakular editor shows the trees as they run.
- 🕸️ [TimedPetriNetEditor](https://github.com/Lecrapouille/TimedPetriNetEditor) explores Petri nets for concurrent processes and GRAFCET as an alternative to behavior trees for industrial robotic cells. It also supports production flow analysis, including critical circuits. Integration with RobotIK is still in progress.

---

## 👀 What a RobotIK plugin looks like

The [PickAndPlace demo](demos/PickAndPlace) uses a camera on the wrist to locate a cube and a suction cup to pick it up. Its code, models and scenarios form a **plugin** that RobotIK loads when you select the demo.

```text
📦 demos/PickAndPlace/
┣ 📄 plugin.yaml     ⬅️ the name of the plugin and the list of its scenarios
┣ 📂 worlds/         ⬅️ what exists
┣ 📂 src/            ⬅️ the skills, in C++
┣ 📂 scenarios/      ⬅️ what happens and what is checked (+ the behavior tree)
┗ 📂 experiments/    ⬅️ the variants to compare
```

The files name each other with paths from the folder of `plugin.yaml`. The manifest, an experiment or a factory names scenarios. A scenario names its world and the optional files of its controller and its story. A world takes its robots from an asset pack, shared by several plugins ([Worlds, scenarios and experiments](doc/concepts/02-worlds-scenarios-experiments.md)).

![plugin.yaml, an experiment and a factory name scenarios. A scenario names its world and optional files: behavior tree, PDDL domain, story, dialog script, trajectories, GRAFCET. A world takes its robots from an asset pack: a robot file and a URDF.](doc/images/plugin-files.svg)

### 🌍 1. The world: what exists

The [world file](demos/PickAndPlace/worlds/pick_place_cell.world.yaml) puts the cube on the table. The `use` line loads the arm and its camera. The two ranges let the starting position vary by 2 cm in each direction.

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

### 🔧 2. The skills: what the robot knows how to do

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

A skill only sees the robot and what the robot **believes** (`RobotContext`): never the simulator, never the true position of the cube. This is what lets the same skill run on a real robot. The cup can sense suction, but it cannot know which object it holds: the skill writes the label of the cube it was sent to. The test reads the true world to check which cube landed in the box.

When the run starts, the [plugin](demos/PickAndPlace/src/PickPlaceLogic.cpp) registers each skill with a name, the **resources** it needs (the arm, the gripper, the camera) and its conditions:

```cpp
robotik::SkillSpec grasp = describe("Grasp(" + name + ")", gripper);  // name, resources, priority
grasp.preconditions.push_back({ "gripper is empty", ... });
skills.add<robotik::GraspSkill>(std::move(grasp), name);              // the skill "Grasp(red_cube)"
```

The **skill scheduler** then makes sure that two skills never use the same arm at the same time, and stops a skill whose camera breaks.

### 🌳 3. The behavior tree: in which order

The tree only uses the names of the skills. It says the order, and what to do when a step fails:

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

#### 💬 How a request becomes a goal

The [PickAndPlace dialog](demos/PickAndPlace/scenarios/pick_and_place_chat.scenario.yaml) starts with a request to put a cube in the bin. The robot asks which cube. When the person chooses red, the mission has enough information to request `(in red_cube box)`.

The program lists the requests it accepts. The language model selects one and fills in the details. RobotIK checks the object and destination before the planner starts. The skills control the arm and gripper.

The demo uses a [scripted model](demos/PickAndPlace/scenarios/pick_and_place_chat.dialog_script.yaml) so you can repeat the conversation offline. The desktop hosts can also [connect to a language model](doc/concepts/11-talking-to-the-robot.md).

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/PickAndPlace/scenarios/pick_and_place_chat.scenario.yaml --trace
```

### 🎬 4. The scenario: what happens, and what is checked

The scenario puts it together: this world, this tree, these faults, and **the assertions that decide whether the mission succeeded**. Here, the camera breaks at 0 s, comes back at 1 s, and breaks for good at 3 s:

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

### 🖥 5.1. Graphical simulation

Open the scenario in **robotik-sim** to watch the robot and inspect the mission as it runs. Use the run bar to play, pause or advance one step at a time.

![robotik-sim showing the 3D scene and panels for inspecting a robot mission.](doc/images/simulator.png)

- 🤖 **Robot** lets you inspect joints, sensors and the tool.
- 🌳 **Mission** shows the behavior tree or plan, active skills, shared resources and assertions.
- 👁 **Autonomy** lets you compare the robot's beliefs with the simulated world and camera images.

Select a skill or resource to see its state in the Inspector. The [Getting started tutorial](doc/tutorials/01-getting-started.md) explains the controls and workspaces.

### 💻 5.2. Headless simulation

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

The arm finished in 9.05 seconds of simulated time. All five checks passed. The program returned exit code 0.

In this run, the simulator produces no camera images. The setting `blind: truth` lets the simulator supply the cube's position when the camera is available. This tests how the arm handles the outage. To evaluate the camera and detector, follow [See and grasp](doc/tutorials/09-see-and-grasp.md).

### 🧪 6. The experiment: the same task, several ways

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

## 🔬 Physics: as simple as your question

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

The good habit: keep the scenario at `abstract`, and add a `rigid` case to the experiment, as above. The same task is then judged at both levels, and the report says which level each run used. The robot itself can also be simulated more or less finely: the arm of the pick-and-place follows its joint commands in MuJoCo, the humanoid is a full floating body with motor gains and contacts, and the fly flies by plain kinematics. Details: [Physics fidelity](doc/reference/scenario-file.md#-physics-fidelity).

Perception works the same way. A car simulator may give the car the lane marks and the pedestrians instead of a photo-realistic image to process; a test of a plan may give the robot the true pose of the cube instead of running a detector. The scenario chooses, per object, and **the report says it**:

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

## 🚀 Quick start

Linux only, plain `make` (no CMake). macOS is not supported: the simulator needs a newer OpenGL version than the 4.1 available on macOS.

```bash
git clone https://github.com/Lecrapouille/RobotIK --recurse-submodules
cd RobotIK
make

./build/linux-gcc-debug/bin/robotik-sim          # Tutorials and Demos menus: every plugin and its scenarios
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/PickAndPlace/scenarios/pick_and_place.scenario.yaml
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/Painter/experiments/painter.experiment.yaml --report painting.json
./build/linux-gcc-debug/bin/robotik-demo-pick-and-place-rl --policy converged --envs 16 --threads 8 --episodes 32
```

You can also [open the simulator in a browser](https://lecrapouille.github.io/Robotik/robotik-sim.html) with WebGL 2. See [the browser version](doc/tutorials/01-getting-started.md#-the-browser-version) for its limits and build instructions. The same sources also build for [ExaequOS](https://www.exaequos.com).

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

RobotIK started as a small project to learn **inverse kinematics** while I was preparing to apply for a job at a robotics company. That is where the **IK** in the name comes from: computing the joint angles that bring a robot arm's tool to a target position.

Over time, it became a library built around simulation. Its design grew from problems I encountered at work: stacking the correct layers that work well together for robot planning, testing robot behavior, and understanding failures.

I wanted a tool that brought these parts together:

- 🐢 With **ROS**, I could use Gazebo and RViz, but I also had to learn and manage middleware, nodes, launch files and message types.
- 🚗 With **autonomous car simulator**, standards such as [OpenSCENARIO](https://www.asam.net/standards/detail/openscenario/) structure scenarios, describing a situation, run it, and judge the result. I wanted something similar for robot missions.
- 🕸️ In my professional robotics projects, I found it difficult to debug the planner, behavior tree, skills and shared resources together. Each had its own tools, logs and clock.

---

## 📝 License

RobotIK is dual-licensed: GNU GPL v3 or later, or a commercial license for those who cannot use the GPL. See [LICENSING.md](LICENSING.md).
