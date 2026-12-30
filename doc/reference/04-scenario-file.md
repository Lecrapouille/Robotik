# 🎬 The scenario file

[⏫ Reference](README.md)

![The files of a plugin: the scenario is framed, in the middle; it names its world and its optional files, and the dialog script, the trajectories and the GRAFCET are framed too.](images/files-scenario.svg)

A scenario file (`x.scenario.yaml`) says what happens in a [world](02-world-file.md) and how to judge it: the controller that drives the robots, how real the perception and the physics are, the faults, the end of a run and the assertions. It is the centre of the files of a plugin: `plugin.yaml`, an experiment and a factory name scenarios, and a scenario names its world and its optional files. This page lists every key of a scenario, and the keys of the small files that only a scenario reads: the GRAFCET, the language model and its script, the trajectories. How to put the keys together to answer a question: [Design a scenario](../guides/design-a-scenario.md).

A complete example (the repository file does not use every key):

```yaml
scenario:
  id: pick_and_place
  description: Pick the red cube and put it in the box.
  world: worlds/pick_place_cell.world.yaml          # relative to the package root
  seed: 42

  controller:
    behavior_tree: scenarios/pick_and_place.bt.yaml   # the default strategy
    decision_period: 0.05     # s; the tree decides every 50 ms, the skills move at each step (default 0: each step)

  trajectories:
    drop: scenarios/trajectories/drop.trajectory.yaml

  perception: { fidelity: truth }   # the true poses; sensed (default) draws the cameras

  faults:
    - { at: 4.0, resource: wrist_camera, action: disable }
    - { at: 6.0, resource: wrist_camera, action: restore }
    - { resource: gripper, rate: 0.01 }        # random: 1 % chance per second

  timeout: 60
  stop_when: (inside red_cube box)

  assertions:
    - controller.success
    - (inside red_cube box)
    - { condition: (== (collision_count robot) 0), phase: always }
```

| Key | Role |
|-----|------|
| `world` | The world file, relative to the package root (see below) |
| `seed` | Master seed. The layout, the sensor noise and the random faults come from it |
| `controller` | The default strategy: a `behavior_tree`, a goal for the PDDL `planner` ([The PDDL planner: reference](06-pddl-planner.md)), or a `grafcet` ([GRAFCET](#-grafcet)). One of them at most. Without it, the plugin scenario logic drives the robot. `decision_period` (s, default 0: each step) is the time between two decisions: the controller ticks at this period; the skills, the faults, the robots and the sensors go on at each step, so a slow decision does not make a jerky move. One thread and one clock, so a run with a period gives the same result each time |
| `mission` | The role of the robots, in place of a `controller`: a section, or the path of an `x.mission.yaml` file ([Mission](#-mission)) |
| `trajectories` | Named paths, one file each ([Trajectories](#-trajectories)) |
| `perception` | Where the beliefs come from: `fidelity`, `overrides`, `noise`, `max_age` ([truth, description and belief](../concepts/02-worlds-scenarios-experiments.md#-truth-description-and-belief)), where they are written: `frame` ([Belief frame](#-belief-frame)), and if the objects are tracked: `tracking` ([Track the objects](#-track-the-objects)). A `sensed` level has the cameras drawn by the GPU: a host without OpenGL (`robotik-run`) refuses it ([Simulated and real sensors](../concepts/12-simulated-and-real-sensors.md)). `blind` is removed: a load error says what to write |
| `faults` | Planned (`at`) or random (`rate` per second) faults. A fault makes a resource unavailable, and those that share a joint with it ([A part and its whole](../architecture/08-resources.md#-a-part-and-its-whole)). A name that no device nor group has is a load error |
| `physics` | What simulates the world, `backend`: `mujoco` (default) or `external` ([Another simulator](#-another-simulator)); physics fidelity: `abstract` (default) or `rigid`, per entity (see below) |
| `physics.locomotion` | How the simulation moves the mobile bases: `ideal`, `kinematic` (default) or `dynamic` ([Locomotion](#-locomotion)) |
| `localization` | Where the base pose of the skills comes from: `truth` (default) or `plugin` ([Localization](#-localization)) |
| `hearing` | What a microphone gives of a sentence: `text` (default) or `meaning` ([Hearing](#-hearing)) |
| `clock` | The hour at the start of the run: `time_of_day`, and `offset` in seconds ([Time of day](#-time-of-day)) |
| `timeout` | Maximum simulated time, in seconds |
| `stop_when` | A condition that ends the run as soon as it is true |
| `story` | What the actors of the world do: places, variables, events ([The story of a scenario](07-story-file.md)) |
| `inputs` | What changes from one run to the next, with its limits ([Inputs](#-inputs)) |
| `constraints` | Conditions that the values of the inputs must meet ([Inputs](#-inputs)) |
| `assertions` | What is checked ([Assertions](#-assertions)) |

`controller.arguments` gives values to the keys of the tree, such as `{ object: green_cube }` for `Detect(${object})`. They replace the values of its `Blackboard` section ([Keys in the names](05-behavior-tree-file.md#-keys-in-the-names)).

**File names.** Every file named in a world, scenario or experiment file (`world`, `behavior_tree`, `trajectories`, `scenario`, a URDF path) is relative to the **package root**: the folder of `plugin.yaml`. It is the same in every file, whatever the folder of the file:

```text
📦 doc/tutorials/HelloWorld/            ⬅️ package root
┣ 📄 plugin.yaml
┣ 📂 worlds/
┃ ┗ 📄 arm.world.yaml             ⬅️ "worlds/arm.world.yaml"
┣ 📂 scenarios/
┃ ┗ 📄 skills.scenario.yaml       ⬅️ "scenarios/skills.scenario.yaml"
┗ 📂 experiments/
  ┗ 📄 hello.yaml                 ⬅️ names "scenarios/skills.scenario.yaml" too
```

A name may not leave the package. `..` and symbolic links are allowed, but the real file (its canonical path) must be inside the package folder; an absolute path is refused. Otherwise the load fails with the reason. So a package is a closed folder: you can copy or install it as a whole. A model of an asset pack is named by its id (`robotik.tools.vacuum`), not by a path.

## 🎩 Mission

A `mission` says what the robots are for, and the mission finds the steps ([A role instead of a script](../concepts/13-roles.md)). It replaces `controller.behavior_tree`, `planner` and `grafcet`; `controller.decision_period` stays. It needs a `domain` and one of `goals`, `serve`, `keep` and `rest`. Write the section in the scenario, or in a file `x.mission.yaml` that several scenarios share:

```yaml
scenario:
  mission: scenarios/cafe.mission.yaml
  dialog: { script: scenarios/cafe.dialog_script.yaml }
```

| Key | Default | Meaning |
|-----|---------|---------|
| `domain`, `facts`, `rules` | `domain` is required | What the robot knows: the PDDL domain, true facts, rules in Prolog ([keys](06-pddl-planner.md#-what-the-robot-knows)) |
| `role` | the default of the dialog | Who the robot is and how it talks: the `system` text of the [dialog](#-dialog). Not with `dialog.system` |
| `goals` | none | Literals to reach together at the start, without being asked |
| `serve` | every goal offered | Goals that a person may ask, among those that the plugin offers (`PlanningDomain::offer`). An argument with `?` is said by the person or asked by the robot; an object is fixed, and another value is refused. Each predicate once |
| `keep` | none | Literals that must stay true, for every object that an argument with `?` may be: `(tidy ?toy)`. The robot restores them one at a time ([What must stay true](../concepts/13-roles.md#-what-must-stay-true)). Each predicate needs an observer or a rule ([Rules](../concepts/08-pddl-planner.md#-rules-what-follows-from-what-the-robot-knows)) |
| `retry` | 30 | Seconds before the robot tries again an object of `keep` that it could not restore |
| `rest` | none | Literals to reach when there is nothing else to do. A request interrupts it |
| `recipes` | none | Known ways to reach some goals, tried in this order before the planner (table below) |
| `patience` | 30 | Seconds that the robot waits for an answer before it gives up the goal |
| `planning` | see the page | How the planner searches: `replan`, `verify`, `latency`, … ([keys](06-pddl-planner.md#-how-it-searches)) |

`goals`, `serve` and `rest` take a list, or one literal alone. With a mission, `dialog.on_busy` is `queue` by default (a request waits for its turn) and `dialog.narrate` is `true`. The keys of a mission file cannot use the `inputs` of the scenario nor be replaced by an experiment: write the section in the scenario for that.

Each item of `recipes` is a behavior tree or a GRAFCET, and the goal it achieves ([Recipes](../concepts/13-roles.md#-recipes-when-somebody-knows-the-way)):

| Key | Default | Meaning |
|-----|---------|---------|
| `achieves` | required | One literal. An argument with `?` takes any object of its type |
| `when` | always | Literals that must be known to be true before it starts. Their `?` arguments are those of `achieves`, with the same types: `(holding ?box)` is refused |
| `behavior_tree` | none | A `x.bt.yaml` file. The object of `?cube` is the value of its key `cube` ([Keys in the names](05-behavior-tree-file.md#-keys-in-the-names)). This key or `grafcet` |
| `grafcet` | none | `file`, `success`, `failure` and `inputs` as in [GRAFCET](#-grafcet). `success` is required, `events` is refused, and `achieves` has no `?` |
| `exclusive` | false | `true`: the planner never works on this goal, also when the recipe fails |
| `timeout` | none | Seconds allowed; then the recipe failed and its skills are cancelled |

With `keep`, a run without a `dialog` does not end by itself: give a `timeout` or a `stop_when`. Without a `dialog`, the run ends when the goals and the rest are done: the controller succeeds when all are reached. With a `dialog`, it ends as described in [The sentences of the user](#-the-sentences-of-the-user), once the robot is at rest again.

## 🏭 GRAFCET

A [GRAFCET](glossary.md#-mission) can drive the skills in place of a behavior tree. Automation engineers write the sequence of an industrial cell in this form. Draw it with [TimedPetriNetEditor](https://github.com/Lecrapouille/TimedPetriNetEditor) and save it as `x.grafcet.json`, with the type GRAFCET. `demos/PickAndPlace/scenarios/pick_and_place_grafcet.scenario.yaml` uses it:

```yaml
  controller:
    grafcet:
      file: scenarios/pick_and_place.grafcet.json
      success: X11              # the End step
```

| Key | Role |
|-----|------|
| `file` | The `.grafcet.json` file, from the package root (required). Another type of net is a load error |
| `success` | A receptivity that ends the run with a success, as `X11` (step 11 is active) |
| `failure` | A receptivity that ends the run with a failure, as `Safety:X2` |
| `inputs` | Operator inputs at the start, over the values of the file: `{ Dcy: 1 }` |
| `events` | Operator inputs changed during a run without a person: `{ at: 2.0, input: AU, value: 1 }`, or `{ at: 5.0, input: Rearm, pulse: true }` for a push button (1 during one cycle) |

Without `success` and `failure`, the GRAFCET runs until `timeout`, and the assertions give the verdict.

An action of a step names a skill. The skill is requested when the action starts, and cancelled when the action stops before the end of the run. A receptivity reads the beliefs only:

| In a receptivity | True when |
|------------------|-----------|
| `done(S)` | the run of skill `S` that this GRAFCET requested succeeded, and the action is still on |
| `failed(S)` | this run failed or was cancelled, and the action is still on |
| `running(S)` | skill `S` waits, runs or stops |
| `holding(red_cube)` | the observer `holding` of the planning domain says true ([observers](06-pddl-planner.md)) |
| `500ms/X2` | step 2 has been active for 500 ms |
| any other name | an operator input (a button of the simulator, or `inputs` and `events`) |

An unknown skill in `done`, `failed` or `running`, or an action that is not a skill, is a load error. The metric `grafcet.firings` counts the transitions fired.

### 🔒 Check that the GRAFCET cannot block

`robotik-run x.scenario.yaml --check` loads the scenario, runs nothing, and looks for a situation where the GRAFCET blocks: the robot waits for a machine, and the machine waits for the robot. The button **Check liveness** of the Flowshop panel of `robotik-sim` does the same.

```text
$ robotik-run .../MachineTending/scenarios/wrong_order.scenario.yaml --check
check: 7 situations
  BLOCKED after:
    start
    Goto(stock) starts
    Goto(stock) succeeds, Robot T0 (done(Goto(stock)))
    Load starts
    Load succeeds, Robot T1 (done(Load)), M1 T0 (done(Load))
    Machine(m1) starts
    Machine(m1) succeeds, M1 T1 (done(Machine(m1)))
  Robot waits in X2 (Wait M2) for M2:X2
  M1 waits in X2 (Finished) for done(Transfer)
  M2 waits in X0 (Empty) for done(Transfer)
  never fires: Robot T2 (M2:X2)
  ...
check: the GRAFCET can block
```

The check explores every situation the GRAFCET can reach (its reachability graph) with the rules of the GRAFCET: the transitions that can fire fire together. Between two situations, one thing happens: a requested skill gets its resources and starts, a running skill succeeds, or an input changes. A situation is a blocking when no skill runs, a step still waits, and no value of the inputs lets it go. The exit code is 2 when the GRAFCET can block, 0 when it cannot or when the scenario has no GRAFCET, and 1 when the scenario does not load.

| The check… | Because |
|------------|---------|
| never finds two skills that block each other on resources | the scheduler gives a skill all its resources at once, or none |
| finds the blockings of the parts: a machine full, the robot waiting for it | the steps of the GRAFCET of a machine say whether it is empty, works or holds a part |
| assumes that every skill succeeds | a blocking after a failed skill is not found; `failed(S)` is never true |
| gives any value to operator inputs, observers, and receptivities with a time or an edge (`3s/X2`) | it cannot know them before the run; they are listed as `inputs taken as free` |
| lists the transitions that never fire | a branch for a failed skill, or a mistake |

The capacity of a machine (how many parts it holds) is the GRAFCET of the machine: a machine with two places has two branches, or two graphs.

### ⏱ Cycle time

`robotik-run x.scenario.yaml --flowshop graph.json` runs the scenario, then measures how fast the cell repeats its work (the chronometer): the cycle time, the critical circuit (the loop of operations that sets it) and the resource that limits it. It writes the event graph for [TimedPetriNetEditor](https://github.com/Lecrapouille/TimedPetriNetEditor). A skill that loads or unloads a machine must reserve the resource of the machine: that is how the chronometer sees the parts go from one to the other. The Flowshop panel of `robotik-sim` shows the same measure (`include/RobotIK/Simulation/Package/EventGraph.hpp`).

## 🎛 Inputs

One scenario often has variants: the visitor arrives early or late, the host is here or not, the cube is 10 cm to the left. An **input** names what changes from one run to the next, with its limits. The run chooses its value; without a choice, the input takes its default.

```yaml
scenario:
  id: check_in
  world: worlds/hall.world.yaml
  timeout: "${input.limit}"
  inputs:
    says_first: { one_of: [nothing, name, all] }       # default: the first
    arrival:    { range: [-1200, 2400], step: 600 }    # default: the min
    host_here:  { one_of: [true, false], default: true }
    speed:      { uniform: [0.8, 1.2] }                # default: the middle
    noise:      { normal: { mean: 0, sigma: 0.01 } }   # default: the mean
    limit:      { range: [10, 120], default: 60 }
  constraints:
    - (implies (input says_first nothing) (>= (input arrival) 0))
  assertions:
    - (implies (input host_here false) (said robot host_absent))
```

| Key of an input | Values | Default |
|-----------------|--------|---------|
| `one_of` | A list of texts, numbers or booleans | the first |
| `range` + `step` | Numbers from min to max; with `step`, only min, min + step... | the min |
| `uniform` | Any number from min to max | the middle |
| `normal` | `{ mean, sigma }`: any number | the mean |
| `default` | Replaces the default. It must be a value of the input | |

The name of an input has letters, digits, `_` and `-`.

Two places read the value of a run:

- `${input.x}` in any text of the scenario file and of its world file. RobotIK replaces it before it reads the files, as an [override](08-experiment-file.md) does. Put quotes around a value that is only `${input.x}` in YAML. The imported story files (`x.story.yaml`) do not read inputs: give the value to a behavior as an argument (`args: { at: "${input.place}" }`).
- `(input x)` in a condition is the number of `x` (`true` is 1, `false` is 0). `(input x value)` is 1 when `x` is `value`, else 0. An unknown input, a value that `one_of` does not list, and `(input x)` on a text are load errors.

`constraints` are conditions on the inputs only. A run whose values break one is refused at load with exit code 1, and the message gives the values.

The run chooses the values with `robotik-run --input name=value` (repeat it for each input). The run report writes the value of every input, so the run can be played again:

```text
[PASS] default                  seed=1      limit=20 mode=slow controller succeeded at 6 s  time=6
```

```text
wave.scenario.yaml: input 'limit' = '0': outside [1, 60]
```

## 🌐 Another simulator

With `backend: external`, another simulator (Gazebo, a game engine) owns the physics and the time, and RobotIK plays the scenario on what it sends: the time, the base and the joints of each robot, the poses of the props. Nothing is simulated in RobotIK: no ray, no contact, no weld. The story, the assertions and the beliefs work as with MuJoCo.

```yaml
scenario:
  physics:
    backend: external
    metrics: [ visitor_registered ]               # measured by the other simulator
    queries: [ skill_succeeded, skill_started ]   # answered by the other simulator
```

A joint that the other simulator does not send keeps its position; the speed of a joint is its change over a step. The robot clock is the time of the other simulator.

When the other simulator runs the robot software, it knows what RobotIK cannot measure. `metrics` names the numbers it sends, which the conditions read by their names; `queries` names the queries it answers, such as `(skill_succeeded CheckIn)` when the skills run there: they replace the queries of RobotIK of the same name. Each is 0 until the other simulator sends it. A typo in the arguments of such a query is not found at load: the query stays at 0.

## 🔬 Physics fidelity

How finely the physics simulates the objects. The same skills, tree, planner and assertions work at every level.

| Level | Grasp | Release | Use |
|-------|-------|---------|-----|
| `abstract` (default) | the object follows the tool | the object is put on the floor of the container below, at its centre (no fall) | check the logic and the plan, fast |
| `rigid` | the object is a rigid body; a weld holds it to the tool, as it is | the weld goes: the object **falls for real** and stops where it lands | check the task with real positions |
| `contact` | (not available yet) the tool holds by force: it may slip | | study the grasp itself |

```yaml
scenario:
  physics:
    fidelity: abstract        # for every entity
    overrides:                # per entity or actuator
      red_cube: rigid
```

A vacuum cup takes a box by its **top or bottom face**: its tip must be within 2 cm of the centre of that face. A cup pointing up holds a tray from below (DualArm `tray`).

Rules:

- A prop at `rigid`, or every box when a gripper is at `rigid`, becomes a free body of MuJoCo. Its `mass:` matters then (the arm carries it): give a real value, for example `0.05` kg for a 4 cm wooden cube.
- When an object is rigid, the containers are rigid too (static walls), otherwise it would fall through them. A rigid container cannot be randomized.
- A world with rigid props gets a floor even without `floor:`.
- The level does not change during a run.
- Keep the scenario at `abstract` and add the realistic level in an **experiment** case: the same task is then judged at both levels.

  ```yaml
  - id: rigid
    scenario: scenarios/pick_and_place.scenario.yaml
    overrides:
      scenario.physics.fidelity: rigid
  ```

  The report gives the level of each run (`physics` in `--report`): do not compare metrics of two levels.

## 🧭 Localization

A skill reads the base pose of its robot with `robot.base()`. On a real robot nobody knows the true pose of a mobile base: an algorithm estimates it (wheel odometry, landmarks). The simulator knows it. So the robot keeps two bases:

| Base | Read by | Written by |
|------|---------|------------|
| Estimated: `Robot::base()`, `worldPose`, `requireWorldPose` | skills, observers, the scenario logic when it decides | the runtime (`truth`) or the plugin (`RobotRuntime::estimateBase`) |
| True: `RobotRuntime::trueBase()`, `trueWorldPose`, `requireTrueWorldPose` | sensors, rendering, grasp models, truth queries | the backend (`RobotRuntime::measureBase`) |

```yaml
localization: truth    # truth (default) | plugin
```

| Level | The estimated base is | Use it to |
|-------|-----------------------|-----------|
| `truth` | the true base, copied at each step: a mock, as `perception: truth`; `estimateBase` is ignored | test the task without a localization algorithm |
| `plugin` | what the plugin writes with `estimateBase`; the start pose until then | test a localization or a calibration algorithm |

A robot bolted to a table has the same base in both levels. The report gives the level (`localization` in `--report`; the console says it when it is not `truth`).

## 📍 Belief frame

`perception.frame` says in which frame the robot writes the positions of its beliefs.

| Value | Frame | Use |
|-------|-------|-----|
| `robot` (default) | the base frame of a robot alone; the world frame with several robots | an arm on a fixed base: its kinematics work in its base frame |
| `world` | the world frame, as the robot believes it from its estimated base (`localization`) | a robot that walks or rolls and sees with a camera |

A robot that moves cannot keep what it saw in its base frame: a cup seen 1 m ahead stays "1 m ahead" while the robot walks to it. With `world`, the cup stays where the camera saw it. A skill gets a point in its base frame with `toBase(context, p)`, and `isInBaseFrame(context)` tells the frame. With `truth` or `noisy_truth` the mock rewrites the beliefs at each step, so the frame changes nothing for them. Another value is a load error.

```yaml
scenario:
  localization: truth
  perception:
    fidelity: truth
    frame: world            # the robot walks: its beliefs stay in the room
    overrides: { coffee: sensed, espresso: sensed }
```

## 🎯 Track the objects

`perception.tracking: true` gives each object of the beliefs a doubt on its position and a confidence that it is there. It is off by default: the beliefs then accept a detection nearer than 10 cm, as before. A map turns it on with settings:

| Key | Default | Meaning |
|-----|---------|---------|
| `range` | 3 m | beyond this distance from the camera, a miss is no evidence |
| `smallest_size` | 16 | an object that would look smaller than this in the picture (pixels, its largest side) gives no evidence by a miss: calibrate it for the detector (YOLOX nano: 40 for a cup) |

| What | Without tracking | With `tracking: true` |
|------|------------------|-----------------------|
| Gate | a fixed jump of 10 cm | the doubt of the belief and of the measure (Mahalanobis distance, 95 %) |
| Doubt | none | small after many detections, larger while the object is not seen, at most the doubt of a prior (30 cm) |
| Not detected | nothing changes | a picture that should show the object lowers its confidence slowly; out of view, hidden behind another detection or too far (3 m): nothing changes |
| Lost object | kept where it was | kept where it was; the next detection of its name anywhere finds it again, at the measured height |
| Detection of a class | ignored | a detection labelled `cup` (the `kind:` of the world entities) with a 3D point updates the cup that fits it best; it never finds a lost cup |
| Conditions | `(visible o)`, `(located o)` | `(confirmed o)`, `(visible o)`, `(located o)`: see [conditions on the beliefs](05-behavior-tree-file.md#-a-condition-on-the-beliefs) |
| Metrics | — | `track.losses`, `track.reacquisitions`, `track.refused` (detections of a name out of the gate) |

An object goes through four states: tentative (not confirmed yet), confirmed, occluded (confirmed, not seen when last in view) and lost (confirmed once, then missed for about 0.5 s). The end of a track never removes the object from the beliefs. The Inspector of `robotik-sim` shows the state of each object. Track in the world frame (`frame: world`) when the robot moves.

```yaml
scenario:
  perception:
    fidelity: truth
    frame: world
    tracking: { smallest_size: 40 }   # YOLOX nano misses smaller cups
    overrides: { coffee: sensed, espresso: sensed }
  assertions:
    - (confirmed coffee)
    - (located coffee)
    - (== track.losses 0)
```

## 🛞 Locomotion

A [mobile base](02-world-file.md#-sensors-and-actuators) (`type: mobile_base`) rolls on its wheels. The simulator can move it in several ways, from the fastest to the most faithful. The skills, the localization and the assertions are the same at every level. The cell moves the base itself: a scenario logic does not plug a backend for it.

| Level | How the base moves | Use it to |
|-------|--------------------|-----------|
| `ideal` | each wheel turns at its command at once, without slip; the base moves as the robot file says | test the task and the controller, fast |
| `kinematic` (default) | each wheel follows its command with a delay of 50 ms (to 63 %), without slip | test the controller and the localization with wheels that do not react at once |
| `dynamic` | MuJoCo moves the wheels and the base: forces, masses, slip, contacts; the wheels roll on free rollers | study the mechanics, a load, a collision, a slippery floor |

```yaml
scenario:
  physics:
    locomotion: kinematic     # ideal | kinematic (default) | dynamic
```

The `KinematicBase` backend moves the base at the `ideal` and `kinematic` levels ([Backends](../architecture/07-backends.md#-the-backends-today)). A scenario logic finds it with `dynamic_cast<KinematicBase*>(runtime.backend())`, for example to give the real wheels other sizes than the robot file at each run (`KinematicBase::setLayout`). At `dynamic` the cast gives null: the wheels are the size of the URDF, and the errors come from slip.

At `dynamic`, MuJoCo moves the base in the physics of the world. The cell gives the base a free joint and the world a floor. MuJoCo then adds rollers around each wheel of the robot file:

- Mecanum and omni wheels get eight free rollers. Each roller turns on an axis set by the shares of the wheel table: 45 degrees for Mecanum, along the rim for omni. Only the rollers touch the floor.
- A normal wheel (`differential`) gets one tyre.
- The links in `casters` of the actuator slide with a friction of 0.01 ([World file](02-world-file.md#-sensors-and-actuators)).

The rollers are free joints of MuJoCo only: Pinocchio, the skills and the joint arrays still see the wheel joints alone. The floor, or the other body, gives the friction of a contact (`floor: { friction: 0.02 }` is ice). The URDF gives the masses, and the collision shape of the chassis gives the contacts with walls and loads.

The URDF must agree with the robot file: each wheel joint within 1 cm of the place in the wheel table, on a horizontal axle, turning the way the table says. Else the start fails and names the joint. Kinematic levels never check this, because they do not read the URDF.

Rules:

- `physics.locomotion` in a world without mobile base is a load error.
- At `ideal` and `kinematic`, the base moves outside the physics engine: it cannot push nor hit a body. A world with a mobile base and a `type: body` entity or a rigid prop is then a load error; use `dynamic`.
- At `ideal` and `kinematic`, a robot carried by the base ([A robot on a robot](02-world-file.md#-a-robot-on-a-robot)) gets `KinematicJoints` from the cell. Any other robot in a world with a mobile base needs a backend from the scenario logic: else the start fails and names the robot. At `dynamic` all the robots share MuJoCo.
- With `physics: { backend: external }`, the other simulator moves the bases, and `locomotion` is a load error.
- Keep the scenario at the default level and compare the levels in an **experiment**, with the same seeds (LineFollower `experiments/locomotion_levels.experiment.yaml`):

  ```yaml
  - id: mecanum_ideal
    scenario: scenarios/grid_mecanum.scenario.yaml
    overrides:
      scenario.physics.locomotion: ideal
  ```

The report gives the level (`locomotion` in `--report`, empty without mobile base; the console says it when it is not `kinematic`).

## 👂 Hearing

A `microphone` gives the robot the words of the sentences said near it ([Perceiving people](../concepts/10-perceiving-people.md#-hear-a-perfect-transcript-first)). A sentence of the story can also carry its meaning: the slots it tells and asks ([What a sentence means](07-story-file.md#-what-a-sentence-means)). A real robot must find the meaning in the words itself, with a parser or a language model.

```yaml
hearing: { fidelity: meaning }    # text (default) | meaning
```

| Level | The microphone gives | Use it to |
|-------|----------------------|-----------|
| `text` | the words and the id of the sentence | test the understanding of the robot |
| `meaning` | the words, and the slots the sentence tells and asks (`Microphone::Heard::tells`, `asks`): a mock of the understanding | test the dialogue without a model of the language |

The report gives the level: `hearing` in `--report`, and `microphones: perfect transcript and meaning` in the perception of the console. The queries `(told who slot)` and `(asked who slot)` read the story, not the microphone: they work at both levels.

## 💬 Dialog

A `dialog` block lets people talk to a robot: a language model reads what the microphone of the robot hears and calls a dialog tool ([Talking to the robot](../concepts/09-talking-to-the-robot.md)). The robot needs a `microphone` and a `speaker`.

The C++ decides what a person may ask, never the scenario. The model receives every skill with a description (`SkillSpec::description`: the generic skills `Home` and `Stop` have one), every predicate that the scenario logic offers with `PlanningDomain::offer("in")` (the dialog tool `achieve_in`), and every dialog tool that it binds. A scenario cannot hide one of them.

```yaml
controller:
  planner:
    domain: scenarios/pick_and_place.domain.pddl   # no goal: it waits for the requests
dialog:
  system: You are a robot arm in a workshop. Answer in French, in one sentence.
  user:
    - "Prends un cube et mets-le dans le bac."
    - "Le rouge."
  defaults: { in: { bin: box } }
  script: scenarios/pick_and_place_chat.dialog_script.yaml
  narrate: true
  acknowledge: "D'accord."
hearing: { fidelity: text }
```

| Key | Default | Meaning |
|-----|---------|---------|
| `system` | a default | Who the robot is, how and in which language it talks: the first words of the prompt |
| `user` | none | What a person says, in order ([The sentences of the user](#-the-sentences-of-the-user)) |
| `defaults` | none | Values that the robot never asks for, by dialog tool then by argument. `in` is the goal `achieve_in`; another name is a dialog tool of C++. An unknown dialog tool or argument, or an object of another type, is a load error |
| `model` | `scripted` | The language model, by its name: `local` is the file `local.llm.yaml` of the folders of models ([The model file](#-the-model-file)). `scripted` plays the `script`. Leave it out: the person who runs the scenario chooses the model |
| `script` | none | The replies of the scripted model: a file `x.dialog_script.yaml` |
| `robot` | the only robot | The robot that listens and speaks |
| `narrate` | `false` | Says each step of a plan as it starts, and how the goal ends |
| `on_busy` | `refuse` | A request while a goal runs: `refuse` (the robot says it is busy) or `replace` (the new goal replaces the old one). With a [`mission`](#-mission) the default is to do it next |
| `acknowledge` | `OK.` | What the robot says when a skill or a goal starts |

The keys `tools`, `goals`, `role` and `language` of older scenarios are load errors that name what replaces them.

While a real model thinks, the skill `Reply` of the robot runs and the hosts follow the wall clock at x1; the scripted model answers at once ([The time of the model](../concepts/09-talking-to-the-robot.md#-the-time-of-the-model)). With a `dialog`, the planner may have no `goal`: it waits for a request. The end of a goal does not end the run. With a behavior tree, a `Launch::skill` writes `(memory tool_<skill>)` and the tree starts the skill. A goal offered by the scenario logic needs a planner.

### 🗣 The sentences of the user

Each sentence of `user` comes from a person without a body: `user`. The microphone of the robot hears it at any distance, and `(said user user_1)` is true after the first sentence. The first sentence comes at the start. Each next sentence comes when the robot asks a question, or when the robot has nothing left to do: the model does not think, and no goal and no skill of a request runs.

The run ends when the last sentence is done in the same way (outcome `dialog done`), or when the robot asks a question that nobody will answer. The assertions then give the verdict. Without `timeout`, a scenario with `user` sentences stops after 120 s of simulated time, for safety.

To stop a motion while it runs ("stop!"), or to play several people with precise times, write a [story](07-story-file.md) instead.

What the robot says has an id that the conditions read with `(said robot id)`:

| Id | The robot |
|----|-----------|
| `ask_<param>` | asks for a value (`ask_graspable`); `(asked robot graspable)` is true |
| `say` | answers with words (of the model or of `Launch::say`) |
| `refuse` | says why it does not do a request |
| `acknowledge` | starts a skill or a goal (the words of `acknowledge`) |
| `not_understood`, `cannot_fill`, `too_many_questions`, `model_error` | gives up a request |

`robotik-run x.scenario.yaml --tools` prints the dialog tools offered, their arguments as the model receives them, and the text of the beliefs.

### 🤖 The model file

A model depends on the computer (what is installed, which keys exist), not on the package. Its file `<name>.llm.yaml` is in one of these folders, the first that has the name wins:

1. `~/.config/robotik/llms/` (or `$XDG_CONFIG_HOME/robotik/llms/`): the models of your computer;
2. `share/robotik/llms/` of the install, a link to `data/llms/` in a build folder: the models that come with RobotIK (`local`, `claude`, `openai`, `mistral`).

To use another name of a model (a model made with Ollama), copy `data/llms/local.llm.yaml` to `~/.config/robotik/llms/local.llm.yaml` and change `model:`.

The person who runs the scenario chooses the model of every dialog, as an experiment changes the physics fidelity of a case:

| Where | How |
|-------|-----|
| `robotik-run`, `robotik-sim` | `--llm local` |
| The simulator | the **Model** list of the **Conversation** tab: the models found, the script, or what the scenario says. A model whose key is not in the environment cannot be chosen |
| An experiment case | `overrides: { scenario.dialog.model: local }` |

A scenario without `dialog:` ignores the choice. A name that no folder has is a load error that lists the names found.

```yaml
# data/llms/claude.llm.yaml
llm:
  provider: anthropic
  url: https://api.anthropic.com/v1
  model: claude-opus-5-5
  api_key_env: ANTHROPIC_API_KEY
  max_tokens: 1024
  timeout: 60
```

| Key | Default | Meaning |
|-----|---------|---------|
| `provider` | `scripted` | `openai` (OpenAI, Ollama, llama.cpp: the OpenAI chat format), `anthropic` (Claude), `scripted` (the `script` of the dialog, no network) |
| `url` | none | Address of the API: `http://localhost:11434/v1` for Ollama |
| `model` | none | Name of the model: `qwen3:4b-instruct`, `claude-opus-5-5` |
| `api_key_env` | none | The **name** of the environment variable that holds the key; empty for a local model. A key written in the file (`api_key`) is a load error |
| `temperature` | the default of the model | Randomness of the replies; the Anthropic API ignores it |
| `max_tokens` | `1024` | Longest reply, in tokens. A model that thinks first (Qwen 3) needs several thousand |
| `timeout` | `30` | Longest wait for a reply, in seconds of wall clock |
| `warm_up` | `true` | Sends a request of one token before the run, so that a local server (Ollama) loads the model. The simulated time starts when the model is ready, as a robot loads its model when it boots. Set `false` for a model in the cloud |
| `record` | none | Writes each exchange there as an `x.dialog_script.yaml`, relative to the model file |

The program offers the providers, not the plugin. `robotik-run` and `robotik-sim` link the library `robotik-llm-http` (`openai`, `anthropic`). An application in C++ calls `robotik::addHttpLanguageModels()`, or adds its own provider with `robotik::addLanguageModelProvider`. A provider that the program does not offer is an error when the mission opens. The web page offers `scripted` only. A scenario logic that has its own model (a test double) gives it with `MissionDialog::useModel`, which comes first.

### 📜 The script of the scripted model

`x.dialog_script.yaml` gives, for each sentence heard, the reply of the model. The sentences are compared without case and spaces at the ends; the first line that matches wins.

```yaml
exchanges:
  - heard: "Prends un cube et mets-le dans le bac."
    call: achieve_in             # no cube: the robot asks for it
    say: "Quel cube ?"           # the words of the question
  - heard: "Le rouge."
    call: achieve_in
    args: { graspable: red_cube }
  - heard: "What can you do?"
    say: "I can greet you and go back to my rest position."
  - heard: "I do not know."
    does_not_know: true          # the answer to the classification
```

| Key | Meaning |
|-----|---------|
| `heard` | The sentence of the person |
| `call` | The dialog tool to call; none: no call |
| `args` | The values of the call |
| `say` | The words of the reply when there is no call; with a call, the question the robot asks for a missing value |
| `does_not_know` | When the robot classifies this sentence as an answer: `true` for "I do not know" |

A sentence that no line matches gives an empty reply: the robot says that it did not understand (`not_understood`).

## 🕰 Time of day

A reception robot compares the hour with the time of a meeting. The clock of a run gives the hour, as the time since midnight: `RobotContext::time_of_day` for a skill, the metric `time_of_day` for a condition. A simulated run starts at midnight, or at the hour that `clock:` gives:

```yaml
clock: { time_of_day: "09:40" }                          # HH:MM or HH:MM:SS
clock: { time_of_day: "10:00", offset: "${input.arrival}" }   # 10:00 plus an input, in seconds
```

`offset` moves the hour by an [input](#-inputs): a family of runs then starts at several hours without one file each. The hour goes back to 00:00 at midnight. A skill compares the hour with an hour of a file through `parseTimeOfDay("10:00")` (`Hal/Clock.hpp`), never with `std::chrono`. On a real robot, a `SteadyClock` gives the hour of the computer, and `clock:` changes nothing.

Conditions have no arithmetic: write the hour in seconds, `(> time_of_day 36900)` for "after 10:15".

## 🏁 When does a run end?

A run ends when:

1. the controller (behavior tree, planner, GRAFCET or scenario logic) **succeeds** or **fails**;
2. `stop_when` becomes true;
3. `timeout` is reached;
4. an assertion declared with `stop: true` fails.

`Simulation::outcome()` gives the reason. After the end, the physics may go on (the simulator keeps the image alive), but the verdicts are frozen.

## ✅ Assertions

An assertion is a **condition**, judged at a **moment**.

```yaml
assertions:
  - controller.success                                    # short form: judged at the end
  - { condition: (== (collision_count robot) 0), phase: always }
  - { condition: (< (pose_error easel) 0.002), phase: always }
  - { condition: (on canvas easel), phase: end }
  - { condition: (< (distance robot.tcp red_cube) 0.05), within: 5.0 }
  - { condition: (holding gripper), eventually: true }
  - { condition: (> time 1), at: 2.0 }
  - name: brush loaded before the first stroke
    sequence: [ (skill_succeeded dip), (skill_started mark) ]
  - { condition: (joint_limits_respected robot), phase: always, stop: true }
```

### ⏱ Moments

| Moment | Verdict |
|--------|---------|
| `phase: end` (default) | Judged at the end. During the run, the simulator shows its current value |
| `phase: always` | Must be true at every step. The first violation is kept (value, time) |
| `at: t` | Judged once, at time `t`. Fails if the run ends before |
| `within: t` | Must become true before time `t` |
| `eventually: true` | Must become true before the end |
| `sequence: [...]` | The conditions must become true in this order |
| `response: { trigger, then, within }` | Each time `trigger` becomes true, `then` must hold within `within` seconds ([Answers in time](#-answers-in-time)) |

Two keys change how a step is judged:

| Key | Effect |
|-----|--------|
| `for: t` | With `phase: always`: the condition may stay false up to `t` seconds in a row. A longer run of false steps fails, dated at its start |
| `unknown: skip` | A step where the condition has no answer is not judged (default `fail`). A condition that never has an answer still fails at the end |

### 🔀 Assertions that depend on the run

A scenario with [inputs](#-inputs) has runs where an assertion has nothing to say. "The robot says that the host is absent" is a requirement only when the host is absent. `when:` gives the condition under which the assertion applies:

```yaml
- { condition: (said robot host_absent), eventually: true, when: (input host_here false) }
```

`when:` is judged at the end of the run. When it is false, the verdict is `N/A` (not applicable), whatever the assertion measured during the run. A run with `N/A` verdicts passes, and the report writes them apart: "the vanish never happened" is not "the robot handled the vanish". A `when:` without an answer at the end fails the assertion. `when:` and `stop: true` do not go together, because the guard is known only at the end.

`when:` can read the story too: `when: (event_started vanish)` judges the reaction to a perturbation only in the runs where the perturbation was played.

### ⏳ Answers in time

`response:` checks a reaction each time its cause happens, wherever it happens in the run:

```yaml
- response: { trigger: (said woman hello), then: (said robot welcome), within: 3 }
```

Each time `trigger` becomes true (a rising edge), a deadline of `within` seconds starts. `then` must hold at a step before the deadline. A `then` that holds answers every trigger that waits. The first late answer fails the assertion, with the time of its trigger. A trigger that still waits when the run ends fails too, unless the response says `open_at_end: skip`. A condition without an answer counts as false here: no trigger, no answer.

A query of the past, such as `(said robot welcome)`, stays true once it is true: it answers the later triggers at once. To check each answer, compare counts, or write one assertion per case with `for_each`.

### 🔁 One assertion for several values

`for_each` writes one assertion per value: `${name}` is replaced in every text of the entry. With several names, there is one assertion per combination.

```yaml
- for_each: { slot: [name, host, time] }
  condition: (said woman ${slot})
  eventually: true
```

This gives three assertions, `(said woman name)`, `(said woman host)` and `(said woman time)`. The report shows each one. The `evaluation.assertions` of an [experiment](08-experiment-file.md) and the assertions of a factory read `for_each` too.

### 🧠 Check what the robot believes

The other assertions judge the world. These ones judge the robot: does it know what it does? A robot can be wrong and still look fine for a while. A cup that took the blue cube instead of the red one still holds a cube, and the robot may label it `red_cube` (`GraspSkill` sees the mistake only when its beliefs know where the blue one is). The world shows the mistake only at the end, when the wrong cube is in the box. Compare the belief with the truth to see it when it happens:

```yaml
- { condition: (= (believed (holding red_cube)) (holding gripper red_cube)),
    phase: always, for: 0.1, unknown: skip }
- { condition: (< (belief_error red_cube) 0.01),
    phase: always, for: 0.5, unknown: skip }
- { condition: (< (base_error robot) 0.05), phase: always, for: 1.0 }
```

A belief is often late, and that is not a fault. Choose `for:` from the latency of what feeds the belief:

- The label of a cup comes one step after the contact (the grasp skill reads the vacuum at its next tick).
- A camera updates a belief only at its rate and after its latency.
- A carried object has no belief: `belief_error` has no answer while it is held.
- An observer answers "unknown" when its beliefs are too old: use `unknown: skip`, or the assertion fails at that step.

A failed assertion keeps the **measured value**, the **expected bound** and the **simulated time**. It does **not** stop the run, unless `stop: true`.

### ❓ Conditions

A condition uses the notation of PDDL: the operator comes first, inside parentheses. You read `(< time 30)` as "time is less than 30". The planner goals use the same notation (`(in red_cube box)`, see [the PDDL planner](../concepts/08-pddl-planner.md)), so you learn one way to write a fact.

| You write | It is true when |
|-----------|-----------------|
| `controller.success` | the value is not zero |
| `(< time 30)` | the comparison holds; the operators are `< <= > >= = == !=` |
| `(>= laps (collision_count robot))` | a comparison of two values |
| `(and c1 c2 ...)` | every condition holds |
| `(or c1 c2 ...)` | one condition holds |
| `(not c)` | `c` does not hold |
| `(implies a b)` | `b` holds, or `a` does not hold. When `a` does not hold, the report says `premise false` |

A value is a number, a metric, or a query on the world:

| Value | Measures |
|-------|----------|
| `time` | Simulated time (s) |
| `time_of_day` | The hour of the clock, as the seconds since midnight: 36000 at 10:00 ([Time of day](#-time-of-day)) |
| `controller.success` | 1 if the controller succeeded |
| `mission.done`, `mission.failed` | Goals of a [mission](#-mission) reached (the rest is not counted), and not reached |
| `mission.recipes` | Goals reached by a recipe of the mission, not by a plan |
| `mission.unconfirmed` | Goals that the robot worked for to the end, without a belief that shows the result |
| `mission.keep.satisfied`, `mission.keep.violated`, `mission.keep.unknown` | Objects of `keep` that are as they must be now, that are not, and that the robot does not know about. The three together are all the objects. `mission.broken` is the older name of `violated` |
| `mission.waiting`, `mission.questions`, `mission.replans` | Goals that wait for their turn, questions asked to a person, and new plans of the goals that ended |
| `grafcet.firings` | Transitions fired by a GRAFCET controller ([GRAFCET](#-grafcet)) |
| `motion.<robot>.max_acceleration`, `max_jerk` | Largest measured acceleration and jerk of any joint of the robot since the start, filtered over 20 ms, in the unit of each joint (rad or m per s², s³) ([Joint and linear moves](../concepts/06-joint-and-linear-moves.md)) |
| `motion.<robot>.max_tracking_error` | Largest distance between the reference of a planned move and the measured joint (rad or m) |
| `(input x)`, `(input x value)` | The value of an input of the scenario ([Inputs](#-inputs)) |
| plugin metrics | Any name published by the plugin: `hello.ticks`, `laps`, `cross_track.max`… |
| `(pose_error e)` | How far `e` moved since the start of the episode (m) |
| `(orientation_error e)` | How much `e` turned since the start (rad) |
| `(distance a b)` | Distance between two entities or frames, like `robot.tcp` or `robot.tool0` (m) |
| `(inside a b)` | `a` rests in the container `b`, or is inside the box `b` |
| `(on a b)` | `a` is placed on `b`: a contact under `a`, or touching faces for two props |
| `(touching a b)` | `a` and `b` are in contact |
| `(collision_count e)` | Peak number of simultaneous contacts of `e` with other entities, floor excluded. For the robot, the mounted tool and a carried object are included. The contacts of a tool with the entities of its `touches` are not counted ([Tools](02-world-file.md#-tools)) |
| `(tool_is_attached t robot.flange)` | 1 if the tool `t` is mounted there |
| `(joint_limits_respected robot)` | 1 if every joint is inside its limits (± 1e-3) |
| `(holding g)`, `(holding g object)` | The gripper `g` holds something, or this object |
| `(skill_started s)`, `(skill_succeeded s)`, `(skill_failed s)` | History of the skill scheduler |
| `(believed (p a b))` | What the robot **believes** of the PDDL literal: 1 or 0, no answer when it cannot tell. The value is the one the planner uses: seen by an observer, told by a person, a fact of the scenario, or given by a rule. Without a planner, only the observers answer |
| `(belief_error e)` | Distance between where the robot believes `e` is and where it is (m). No answer when `e` was never seen, its belief is older than `perception.max_age`, or a gripper carries it |
| `(base_error robot)` | Distance between the estimated and the true base ([Localization](#-localization)) (m) |

The story adds its own queries: `(event_done e)`, `(said who id)`, `(at a place)`, `(story_var name)`... ([Queries of the story](07-story-file.md#-queries-of-the-story)). A plugin can add its own queries with `SimulatedCell::addQuery` in `ScenarioLogic::setup`. A `;` starts a comment up to the end of the line. Put a name with spaces between double quotes.

RobotIK reads every condition when the scenario loads. A wrong condition stops the load with exit code 1, and the message names the column:

```text
pick_and_place.scenario.yaml: assertion condition '(< tme 30)': column 4: unknown value 'tme' (did you mean 'time'?)
pick_and_place.scenario.yaml: assertion condition '(inside red_cub box)': column 1: unknown entity 'red_cub' (did you mean 'red_cube'?)
```

The same check refuses a wrong number of arguments and an unknown query. A value that has no answer during the run makes the assertion fail with the reason. Example: `(distance robot.tcp cube)` without a tool gives `Unknown Pinocchio frame: tcp`; use `robot.tool0`.

> **Zero collision does not prove that nothing moved.** The easel can slide under a badly modelled contact. This is why the Painter also checks `(pose_error easel)`. Measure what you care about.

## 📈 Trajectories

A trajectory is a path, in its own file. The scenario gives it a name.

```yaml
# scenarios/trajectories/red_stroke.trajectory.yaml
trajectory:
  type: cartesian
  frame: easel.canvas_mount
  orientation: { rpy: [1.5707963267948966, 0.0, -1.5707963267948966] }
  points:
    - [0.18, 0.12, 0.16]
    - [0.08, 0.08, 0.16]
    - { position: [0.06, 0.08, 0.16], rpy: [1.5707963267948966, 0.0, -1.5707963267948966] }
```

A point is a waypoint: a target, with a name and a duration if you want. [Waypoints and trajectories](../concepts/05-waypoints-and-trajectories.md) explains the two kinds.

| Key | Role |
|-----|------|
| `type` | `cartesian` (default): poses of a link. `joint`: values of joints |
| `frame` | Cartesian: frame of the poses. An entity, `entity.link`, a robot id for its base; the world if empty |
| `tool_frame` | Cartesian: the link that goes to the poses; the work frame of the robot if empty |
| `path` | Cartesian: `joint` (default), the joints move on a smooth move; `linear`, the link follows the straight line |
| `orientation` | Cartesian: the orientation of a point that gives only a position |
| `joints` | Joint: the names of the values of a list point |
| `duration` | Default duration of every point, in seconds. Without it, the player computes it from the speed limits |
| `points` | The waypoints, in order (see below) |

| Point | Form |
|-------|------|
| cartesian, short | `[x, y, z]`: a position, with `orientation` |
| cartesian, map | `{ label, position, rpy` or `quaternion: [w, x, y, z], duration, seed: { joint3: 1.2 } }`; `seed` is the posture where the IK starts |
| joint, short | `[v1, v2]`: one value per name of `joints` |
| joint, map | `{ label, duration, posture: { joint1: 0.5 } }`: a joint not named keeps its value of the point before |

A joint value is in radians for a joint that turns and in metres for one that slides. The URDF of the robots and tools of the world says which, so every joint name must be a joint of the world. The **Save** button of the Teach Pendant panel writes a file in the map form.

In C++, `Mission::requireTrajectory("red")` returns the `Trajectory`. The poses of a cartesian one are moved into the robot base frame. Its frame is placed where the **world file** describes it: if the easel slides during the run, the robot does not know.

## 💻 From C++

A scenario is also a C++ object. This is what Headless does:

```cpp
robotik::AssetResolver const assets = robotik::AssetResolver::standard();
compages::world::World world;
robotik::Simulation simulation(world, robotik::Scenario::load(path, assets));
simulation.reset(robotik::Seed{ 7 });
while (!simulation.finished())
{
    simulation.step(Seconds(0.01));
}
for (robotik::Check const& check : simulation.checks())
{
    if (check.verdict == robotik::Check::Verdict::Failed)
    {
        std::cerr << check.text << ": " << check.detail << '\n';
    }
}
```

`robotik::ScenarioSource` keeps the files as an editable tree (`ConfigNode`): `source.override("world.entities.easel.friction", ConfigNode("0.3"))`, then `Scenario::read(source, assets)`. This is what an experiment does.

Next: write the C++ part, in [Your first plugin](../tutorials/04-your-first-plugin.md).

## 🔗 See also

- [Getting started](../tutorials/01-getting-started.md): run a scenario, break an assertion on purpose.
- [A cube in a box](../tutorials/03-a-cube-in-a-box.md): write an assertion, see what a seed changes.
- [Design a scenario](../guides/design-a-scenario.md): from a question to a verdict, key by key.
- [Find the bottleneck of a cell](../tutorials/10-find-the-bottleneck.md): a GRAFCET controller.
- [A robot that talks](../tutorials/11-a-robot-that-talks.md): the `dialog:` section.
- [Worlds, scenarios and experiments](../concepts/02-worlds-scenarios-experiments.md): truth, description and belief; families of runs.
