# 🌍 Worlds, scenarios and experiments

[⏫ Concepts](README.md)

You can do a lot with RobotIK **without writing C++**: place objects, add sensors, inject faults, decide what "success" means, compare variants. All of this is YAML. This page explains why a run is described by three files, and what each part of RobotIK knows about the world. The keys of each file are in the reference: [the world file](../reference/02-world-file.md), [the scenario file](../reference/04-scenario-file.md) and [the experiment file](../reference/08-experiment-file.md). The tutorial [A cube in a box](../tutorials/03-a-cube-in-a-box.md) writes your first one.

## ❓ Three files, three questions

A RobotIK experiment answers one question:

> **"In this world, when this happens, does the robot succeed? And how do we know?"**

The answer is split into three files. Each one talks about one thing only.

| File | Question | Example |
|------|----------|---------|
| **World** (`worlds/*.world.yaml`) | *What exists, and where?* | the arm, its tool, a cube, a box |
| **Scenario** (`scenarios/*.scenario.yaml`) | *What happens, when does it stop, what do we check?* | "put the cube in the box, in less than 30 s, without collision" |
| **Experiment** (`experiments/*.experiment.yaml`) | *Which variants do we run and compare?* | 3 layouts × 3 seeds |

![An experiment uses scenarios, a scenario uses a world.](images/experiment-scenario-world.svg)

None of these files says **how** the robot solves the task. The scenario gives a default strategy (a behavior tree, or the plugin C++ code); an experiment can replace it. The **same assertions** judge every strategy.

The files live in a plugin folder:

```text
📦 doc/tutorials/HelloWorld/
┣ 📄 plugin.yaml                 ⬅️ lists the scenarios and experiments
┣ 📂 worlds/
┃ ┗ 📄 arm.world.yaml
┣ 📂 scenarios/
┃ ┣ 📄 hello.scenario.yaml
┃ ┣ 📄 wave.scenario.yaml
┃ ┣ 📄 reach.scenario.yaml
┃ ┣ 📄 skills.scenario.yaml
┃ ┣ 📄 skills.bt.yaml            ⬅️ a behavior tree
┃ ┗ 📄 skills_retry.bt.yaml
┗ 📂 experiments/
  ┗ 📄 hello.experiment.yaml
```

HelloWorld keeps its behavior trees next to its scenarios. A plugin with many controllers can put them in their own folder, `controllers/`: the behavior trees (`x.bt.yaml`), the PDDL domains (`x.domain.pddl`) and the GRAFCETs (`x.grafcet.json`). The scenario names them by their path from the root of the plugin (`behavior_tree: controllers/pick.bt.yaml`), and `make` copies this folder with the others.

> **Important.** A scenario or an experiment must be listed in `plugin.yaml`. Otherwise Headless answers `scenario is not in a plugin package`.

> **Important.** RobotIK refuses a key it does not know, in every file (world, scenario, experiment, trajectory, `plugin.yaml`). A typo stops the load with exit code 1 and names the closest key: `scenario: unknown key 'timout' (did you mean 'timeout'?)`. Free values for your scenario logic go under `scenario.parameters`, which is not checked. In a flow map (`{ ... }`), put a text with a comma between quotes: `name: "Pick and place (PA-BT, faults)"`.

### 🏷 File names: the double extension

The name of a file says its role: `<name>.<role>.yaml`. You see what a file is without opening it, and tools (the simulator Files panel, the catalog) use it.

| Double extension | Role | Example |
|------------------|------|---------|
| `.world.yaml` | world | `worlds/arm.world.yaml` |
| `.robot.yaml` | a robot ready for a world: model, home, devices ([Reuse a robot](../reference/03-asset-packs.md#-the-robot-file)) | `worlds/arm.robot.yaml`, `robotik.pollen.microduck` |
| `.scenario.yaml` | scenario | `scenarios/wave.scenario.yaml` |
| `.rl.yaml` | scenario driven by a learned policy (reinforcement learning) | `scenarios/pick_and_place.rl.yaml` |
| `.bt.yaml` | behavior tree | `scenarios/skills.bt.yaml` |
| `.domain.pddl` | PDDL domain of the planner ([The PDDL planner](08-pddl-planner.md)) | `scenarios/pick_and_place.domain.pddl` |
| `.trajectory.yaml` | trajectory ([Trajectories](../reference/04-scenario-file.md#-trajectories)) | `scenarios/trajectories/red_stroke.trajectory.yaml` |
| `.story.yaml` | places and behaviors a story imports ([Behaviors](../reference/07-story-file.md#-behaviors-written-once)) | `scenarios/hall.story.yaml` |
| `.experiment.yaml` | experiment | `experiments/hello.experiment.yaml` |
| `.regressions.yaml` | runs that failed once, played first by an experiment ([Play the failures again](../reference/08-experiment-file.md#-play-the-failures-again)) | `experiments/hello.regressions.yaml` |
| `.grafcet.json` | a GRAFCET drawn in TimedPetriNetEditor, the controller of a scenario ([GRAFCET](../reference/04-scenario-file.md#-grafcet)) | `scenarios/two_parts.grafcet.json` |
| `.llm.yaml` | a language model: provider, address, model, the name of the variable of its key ([The model file](../reference/04-scenario-file.md#-the-model-file)) | `data/llms/local.llm.yaml` |
| `.dialog_script.yaml` | the replies of the scripted language model, for the tests ([The script](../reference/04-scenario-file.md#-the-script-of-the-scripted-model)) | `scenarios/pick_and_place_chat.dialog_script.yaml` |

Rules:

- Use `.yaml`, not `.yml`.
- The file name gives the `id`: drop `.yaml`, drop `.scenario` (the default role), and change every other `.` into `_`. Write this id in the file and in `plugin.yaml`:

  | File | id |
  |------|----|
  | `wave.scenario.yaml` | `wave` |
  | `pick_and_place.rl.yaml` | `pick_and_place_rl` |
  | `hello.experiment.yaml` | `hello_experiment` |

  Without `entries:` in `plugin.yaml`, the catalog reads the id this way.
- `plugin.yaml` and `pack.yaml` keep their fixed names.
- It is a convention: the loaders read the content and do not refuse a file for its name. An older `wave.yml` still loads.

## 🎲 Many runs from one scenario

At a reception desk, a visitor can give a name or say nothing. The visitor can arrive early or late. The host can be present or absent. These three inputs give eight combinations. Each extra input with two values doubles the number of cases.

RobotIK writes each part once and lets the computer build the combinations, as [Esterel](https://en.wikipedia.org/wiki/Esterel) builds the product of small parallel programs:

| Part | Written once, in | Says |
|------|------------------|------|
| Inputs | the scenario (`inputs:`, `constraints:`) | what changes from one run to the next, and its limits |
| Environment | the story | how the people react, whatever the values |
| Expected result | the assertions (`when:`, `response:`) | what must hold, as a function of the values |
| Choice of runs | the experiment (`generate:`) | which combinations to play |

Use [`when:`](../reference/04-scenario-file.md#-assertions-that-depend-on-the-run) to say which runs an assertion applies to. If a run fails, you can [play it again](../reference/08-experiment-file.md#-play-the-failures-again) with the same inputs and seed.

### 🧮 How greedy pairwise selection works

Suppose you want to test every arrival time with the host both present and absent. You also want to test each visitor response with every arrival time and with each state of the host. One case can cover all three pairs at once. For example, a silent visitor who arrives early while the host is present covers these pairs.

- `says=nothing` and `arrival=early`
- `says=nothing` and `here=true`
- `arrival=early` and `here=true`

With [`strategy: pairwise`](../reference/08-experiment-file.md#-generated-cases), RobotIK selects cases before it runs the simulation. The algorithm is **greedy** because it takes the largest gain at each step and never revises an earlier choice.

1. List the combinations of the inputs that the experiment leaves free. Follow the scenario order and change the last input first. Remove combinations that violate the [constraints](../reference/04-scenario-file.md#-inputs).
2. Give each remaining case one point for each input value it adds to the selection. Give it one more point for each new pair of values from different inputs.
3. If no case remains or the best score is zero, stop. Otherwise, select the first case with the best score.
4. Mark its values and pairs as covered. Score the remaining cases again from step 2.

For the reception desk, take the inputs in the order shown below. Each column lists its first possible value in case 1 and its second in case 2. All eight combinations are valid.

| Case selected | `says` | `arrival` | `here` | New individual values | New pairs | Score |
|---|---|---|---|---:|---:|---:|
| 1 | nothing | early | true | 3 | 3 | 6 |
| 2 | name | late | false | 3 | 3 | 6 |
| 3 | nothing | early | false | 0 | 2 | 2 |
| 4 | nothing | late | true | 0 | 2 | 2 |
| 5 | name | early | true | 0 | 2 | 2 |

At first, all eight cases score six points. Case 1 wins the tie. Only case 2 still scores six because it changes all three values. All six remaining cases then score two points. Case 3 comes first. Case 1 already covers silence with early arrival. Case 3 adds silence with an absent host and early arrival with an absent host.

Each pair of columns has four possible pairs of values. After case 5, all twelve pairs appear in the table. With only one free input, the points for individual values ensure that RobotIK selects each valid value once.

### 🚧 Limits of pairwise selection

The greedy algorithm can select more cases than necessary. Ignore the first case in the table and read any two input columns. Rows 2 to 5 still contain all four combinations in those columns.

A fault can also require three values together. The table misses a visitor who gives a name, arrives late and finds the host present. If that situation matters, add it as a case or use `strategy: all` for those inputs.

RobotIK saves simulation time, but it still lists every combination before it selects cases. The limit is 20,000 combinations before the constraints apply. For larger sets, fix some inputs or use `strategy: random`.

## 🔍 Truth, description and belief

Three things must not be mixed:

| | What it is | Who can read it |
|--|------------|-----------------|
| **Ground truth** | The real state of the simulated world: `SimulatedCell::requirePose`, `SimulatedCell::requireQuery` | Assertions, reports, the RL reward |
| **Description** | The world as the file describes it at the start: `SimulatedCell::requireDescribedPose`, `Mission::requireTrajectory` | The scenario logic, to plan (like a map given to a real robot) |
| **Belief** | What the robot thinks: the `Beliefs`, filled by perception | The skills, through `RobotContext` |

Skills see only the `RobotContext`: **they cannot cheat**. The ground truth goes into the belief only when the scenario asks for it, with a **perception fidelity**, as the physics has its own fidelity:

```yaml
perception:
  fidelity: sensed          # sensed (default) | noisy_truth | truth
  overrides:                # per object
    red_cube: truth
  noise: { sigma: 0.005, dropout: 0.1, range: 2.0 }   # for noisy_truth
  max_age: 2.0              # older beliefs are unknown to the planner (s)
```

| Level | Where the belief comes from | Use it to |
|-------|-----------------------------|-----------|
| `sensed` | The detectors, on the camera images | Test the whole chain, perception included |
| `noisy_truth` | The true pose, with gaussian noise (`sigma`, m), misses (`dropout`, a chance per step) and a range (`range`, m) | Test the robustness of a plan without writing a detector |
| `truth` | The true pose, copied | Skip perception: test the plan or the motion only |

`truth` is a **mock**: like a car simulator that gives the lane marks and the pedestrians instead of a photo-realistic image to process. It is a choice, made by the scenario and written in the report: each run says the level of each object (`perception: truth, red_cube: sensed`). The level of an object is its `overrides` entry, or `fidelity`. A `sensed` level needs camera pictures: the simulator draws them, and a host without OpenGL (`robotik-run`) refuses the scenario. The level, not the window, decides: a run is the same in every host ([Simulated and real sensors](12-simulated-and-real-sensors.md)).

**Frame of the beliefs.** With one robot, the beliefs are in its base frame. With several robots, they share the beliefs in the **world frame**: each camera turns its detections into the world with the base pose of its robot, and a skill brings a belief into its own base with `robotik::toBase(context, belief)`, in both cases (`robotik::beliefFrame(mission)` says which frame is used).

**Judge the beliefs too.** The assertions read the truth, so they see a mistake of the robot only by its effect, often at the end. To see a wrong belief when it happens (a cup labelled with the wrong cube, a lost localization), compare the belief with the truth: `(believed ...)`, `(belief_error e)`, `(base_error robot)`, with a tolerance for the latency of the belief ([Check what the robot believes](../reference/04-scenario-file.md#-check-what-the-robot-believes)). The base a skill reads is a belief as well: `localization: truth` makes it the true base, a mock that the report states ([Localization](../reference/04-scenario-file.md#-localization)).
