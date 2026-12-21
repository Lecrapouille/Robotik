# 🧩 Design a scenario

[⏫ Guides](README.md)

[The scenario file](../reference/04-scenario-file.md) lists about twenty keys. A list of keys does not tell you which ones to write, in which order, or how they work together. A good scenario is the answer to one question about the robot, and each key answers a part of that question. In this guide you build the scenario `pick_and_place_faults` of the PickAndPlace demo from its question, one decision at a time, then you run it, break it on purpose, and turn it into a family of runs.

You need to know how to run a scenario and write an assertion ([A cube in a box](../tutorials/03-a-cube-in-a-box.md)).

![The files of a plugin: the scenario is in the middle; it names its world and its optional files.](../reference/images/files-scenario.svg)

## ❓ 1. Write the question first

Write the question in one sentence before you write any YAML. For this guide:

> Does the arm still put the red cube in the box when its wrist camera fails during the run?

Each part of the sentence becomes a section of the scenario:

| Part of the question | Section of the scenario | Step |
|----------------------|-------------------------|------|
| the arm, the red cube, the box | `world` | [2](#-2-choose-the-world-what-exists) |
| put the cube in the box | `controller` | [3](#-3-choose-who-decides-the-controller) |
| its wrist camera | `perception`, `physics` | [4](#-4-choose-what-is-real) |
| fails during the run | `faults`, `story` | [5](#-5-add-what-goes-wrong) |
| does it still… | `timeout`, `stop_when`, `assertions` | [6](#-6-say-when-the-run-ends) and [7](#-7-write-the-verdict) |

If a key answers no part of the question, leave it out. If the sentence has two questions ("and is it fast?"), you can keep one scenario, but each question needs its own assertion.

## 🌍 2. Choose the world: what exists

The world says what exists before the run: here a 6-axis arm with its wrist camera and its vacuum cup, a red cube and a box. Several scenarios share one world: the nominal run, the run with faults, the run with the PDDL planner. Do not copy a world to change one value. Change it from an [experiment](../reference/08-experiment-file.md) (an override) or from an [input](../reference/04-scenario-file.md#-inputs) of the scenario.

```yaml
scenario:
  id: pick_and_place_faults
  description: Pick the red cube and put it in the box, with a camera failure.
  world: worlds/pick_place_cell.world.yaml
  seed: 7
```

The `seed` fixes every random value of the run: the position of the cube (`randomize:` in the world), the noise of the sensors, the random faults. With the same seed, the run is the same. The `id` is the name of the file without `.scenario.yaml`, and `plugin.yaml` lists it.

## 🎛 3. Choose who decides: the controller

The controller drives the skills. Choose it by what you want to write and to test:

| `controller` | You write | Choose it when |
|--------------|-----------|----------------|
| nothing | a scenario logic in C++ (`act`) | the robot follows a loop, a learned policy, or a test of one skill |
| `behavior_tree` | the order of the skills in a [tree file](../reference/05-behavior-tree-file.md) | you know the steps and how to react to a failure |
| `planner` | a goal and a [PDDL domain](../reference/06-pddl-planner.md) | the order of the steps depends on the state, or several robots share the work |
| `grafcet` | a [GRAFCET](../reference/04-scenario-file.md#-grafcet) drawn in TimedPetriNetEditor | an automation engineer gives the sequence of a cell |

A `dialog:` section can come on top of any of them: a person talks, and a language model chooses a skill or a goal ([A robot that talks](../tutorials/11-a-robot-that-talks.md)).

The question is about a known sequence and its reaction to a failure, so a tree is enough. The tree of PickAndPlace tries `Detect(red_cube)` again until it succeeds (`UntilSuccess`): a camera that comes back is seen at once.

```yaml
  controller:
    behavior_tree: scenarios/pick_and_place.bt.yaml
```

## 👁 4. Choose what is real

A simulation can replace a part of the robot with the truth: the poses of the objects instead of the camera images, a weld instead of the contacts of a vacuum cup. This is a mock. Make real what the question is about, and mock the rest: each mock is written in the run report, so a reader knows what was not tested.

| Key | Real | Mock |
|-----|------|------|
| `perception` | `fidelity: sensed`: the detectors read the images | `truth` or `noisy_truth`: the beliefs come from the true poses |
| `physics` | `fidelity: rigid`: free bodies, contacts | `abstract` (default): a held object follows the tool |
| `localization` | `plugin`: the plugin estimates the base | `truth` (default): the true base |
| `hearing` | `text`: the robot must understand the words | `meaning`: the robot gets the meaning of the sentence |

The question is about the availability of the camera, not about the quality of its detector. Mock the detector: the scenario gives the true pose of the cube. The simulator then draws no camera picture, and the run is the same in `robotik-run`, in CI and in the window of `robotik-sim`. A `sensed` scenario needs the pictures, which only a host with OpenGL draws (`robotik-sim`, or `robotik-sim --headless`): `robotik-run` refuses it ([Simulated and real sensors](../concepts/12-simulated-and-real-sensors.md)).

```yaml
  perception: { fidelity: truth }   # the simulator gives the poses: no camera picture
```

## 💥 5. Add what goes wrong

A fault makes a resource unavailable: a skill that needs it fails at once with the reason `unavailable`. A planned fault has a time (`at`); a random fault has a rate per second (`rate`). Choose the times from the steps of the nominal run, so that each fault hits the step you want to test:

```yaml
  faults:
    - { at: 0.0, resource: wrist_camera, action: disable }
    - { at: 1.0, resource: wrist_camera, action: restore }
    - { at: 3.0, resource: wrist_camera, action: disable }
```

The first fault hits the detection: the robot must wait for the camera. The second one comes after the detection, while the arm goes down to the cube: the robot must go on with what it believes, without the camera.

Faults break the robot. People and vehicles that move are a [story](../reference/07-story-file.md): a visitor who comes late, a belt that stops. Use a story when the question is about the world around the robot.

## 🏁 6. Say when the run ends

A run ends when the controller succeeds or fails, when `stop_when` becomes true, when an assertion with `stop: true` fails, or at `timeout` ([When does a run end?](../reference/04-scenario-file.md#-when-does-a-run-end)). Give a `timeout` larger than the time your assertions allow. Then a slow robot fails an assertion that names the cause, not only a timeout.

```yaml
  timeout: 60
```

## ✅ 7. Write the verdict

The assertions are the answer to the question. Judge the result, not the trajectory: "the cube is in the box", not "the arm passed by this point". A trajectory changes each time a skill improves; the result does not.

```yaml
  assertions:
    - controller.success
    - (inside red_cube box)
    - (== (holding gripper) 0)
    - { condition: (== (collision_count robot) 0), phase: always }
    - (< time 30)
```

| Assertion | Part of the question |
|-----------|----------------------|
| `controller.success` | the tree reached its end |
| `(inside red_cube box)` | the cube is in the box: the task is done |
| `(== (holding gripper) 0)` | the cup let go of the cube |
| `(== (collision_count robot) 0)`, `phase: always` | the arm touched nothing, at any step |
| `(< time 30)` | the faults did not make the robot too slow |

An assertion without a moment is judged at the end. `phase: always` judges every step, `within:` gives a deadline, and `sequence:` checks an order ([Moments](../reference/04-scenario-file.md#-moments)). To judge what the robot believes, and not only what it did, compare its beliefs with the truth ([Check what the robot believes](../reference/04-scenario-file.md#-check-what-the-robot-believes)).

## ▶ 8. Run it and read the verdict

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/PickAndPlace/scenarios/pick_and_place_faults.scenario.yaml --trace
```

`--trace` prints each run of a skill. The camera is back at 1 s, and the second fault at 3 s does not stop the robot:

```text
  0.99 s  Detect(red_cube)  FAILED (unavailable: robot.wrist_camera)  (0 s)
  1.01 s  Detect(red_cube)  SUCCEEDED  (0.01 s)
  1.03 s  Approach(red_cube)  SUCCEEDED  (1.84 s)
  2.88 s  Reach(red_cube)  SUCCEEDED  (1.08 s)
  3.97 s  Grasp(red_cube)  SUCCEEDED  (0.01 s)
  ...
  7.17 s  Release  SUCCEEDED  (0.01 s)
  7.19 s  Home  SUCCEEDED  (1.84 s)
[PASS] controller.success  (controller.success = 1)
[PASS] (inside red_cube box)  ((inside red_cube box) = 1)
[PASS] (== (holding gripper) 0)  ((holding gripper) = 0)
[PASS] (== (collision_count robot) 0)  ((collision_count robot) = 0)
[PASS] (< time 30)  (time = 9.05)
[PASS] default                  seed=7      controller succeeded at 9.05 s (perception truth)  time=9.05
pick_and_place_faults: 1/1 runs passed
```

The last line but one gives the mock (`perception truth`): the reader knows that no detector ran.

A scenario that never fails proves nothing. Break it on purpose, on the copy in `build/`, to see that each assertion can fail. Then copy the source file again over the copy (`cp demos/PickAndPlace/scenarios/pick_and_place_faults.scenario.yaml build/linux-gcc-debug/lib/robotik/plugins/PickAndPlace/scenarios/`).

If you ask for a faster robot, `(< time 8)`, the time assertion fails, and the run gives the measured value, the bound and the time (exit code 2):

```text
[FAIL] (< time 8)  (time = 9.05)
[FAIL] default                  seed=7      controller succeeded at 9.05 s (perception truth)  time=9.05
         FAIL (< time 8)  (time = 9.05, expected < 8, at 9.05 s)
pick_and_place_faults: 0/1 runs passed
```

If you remove the `restore` line, the camera never comes back. The tree tries `Detect` 1000 times, once per step of 0.02 s, then gives up: the controller fails at 20 s, long before the timeout, and the cube stays on the table:

```text
[FAIL] controller.success  (controller.success = 0)
[FAIL] (inside red_cube box)  ((inside red_cube box) = 0)
[PASS] (== (holding gripper) 0)  ((holding gripper) = 0)
[PASS] (== (collision_count robot) 0)  ((collision_count robot) = 0)
[PASS] (< time 30)  (time = 20.01)
[FAIL] default                  seed=7      controller failed at 20.01 s (perception truth)  time=20.01
```

This is a new question ("what does the robot do when the camera never comes back?"), and the answer is "it stops and holds nothing", which is safe. Write it as its own scenario if it matters to you.

## 🎲 9. From one run to a family

One run is one position of the cube and one seed. To know that the answer holds in general, play the same scenario with other values. Choose one of two ways:

- An [experiment](../reference/08-experiment-file.md) lists cases: each case changes keys of the scenario or of its world (`overrides`), or adds faults (`setup`), and every case runs with each seed.
- [Inputs](../reference/04-scenario-file.md#-inputs) name what changes inside the scenario, with its limits. An experiment then builds the runs from them (`generate:`). Choose inputs when the number of combinations grows, and give each assertion the runs where it applies (`when:`).

PickAndPlace has an experiment of four cases and three seeds:

```yaml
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
    - id: camera_down_at_start
      scenario: scenarios/pick_and_place.scenario.yaml
      setup:
        - inject_fault: { resource: wrist_camera, at: 0.0, action: disable }
        - inject_fault: { resource: wrist_camera, at: 1.5, action: restore }
```

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/PickAndPlace/experiments/pick_and_place.experiment.yaml
```

```text
[PASS] rigid                    seed=13     controller succeeded at 8.04 s (perception truth) (physics rigid)  time=8.04  (collision_count robot)=0  (distance red_cube box)=0.0151395
[PASS] camera_down_at_start     seed=11     controller succeeded at 9.54 s (perception truth)  time=9.54  (collision_count robot)=0  (distance red_cube box)=0.0149
...
pick_and_place_experiment: 12/12 runs passed
```

## 🐞 Frequent mistakes

- A `timeout` shorter than the time that an assertion allows: the run stops before the assertion can say why.
- An assertion that reads the trajectory: it fails when a skill becomes better.
- A mock that the question needs: with `perception: { fidelity: truth }`, a scenario cannot answer "does the detector find the cube?".
- In a family of runs, an assertion without `when:`: it fails in the runs it does not speak of.
- A fault at a time when the resource is not in use: the run passes, and the fault tested nothing. Read the `--trace` of the nominal run to choose the time.
- A typo in a key or in a condition is a load error (exit code 1), with the closest name: read the message before you change the C++.

## 🔗 See also

- [The scenario file](../reference/04-scenario-file.md): every key.
- [Worlds, scenarios and experiments](../concepts/02-worlds-scenarios-experiments.md): truth, description and belief; many runs from one scenario.
- [Inject a fault and recover from it](recover-from-a-fault.md): make a tree react to a fault.
- [Write a good demo](write-a-good-demo.md): one question per plugin.
- [Pick and place](../case-studies/pick-and-place.md): the demo of this guide.
