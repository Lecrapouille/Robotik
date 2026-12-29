# 🧠 A planned pick and place

[⏫ Tutorials](README.md)

In [tutorial 6](06-skills-and-a-behavior-tree.md), a behavior tree gave the order of the skills. You wrote this order yourself. When the mission changes, or when a step fails, you must write a new tree. A planner finds the order itself: you give it the result that you want (the goal), and it chooses the actions that make the goal true.

In this tutorial you read and run the planned scenario of the PickAndPlace demo. An arm with a camera and a suction gripper (a vacuum cup that holds a part by suction) puts a red cube in a box. The scenario gives no tree, only the goal "the red cube is in the box". Then a camera fault breaks a step, and the planner makes a new plan.

## 📖 The words of the planner

RobotIK uses PDDL, a standard language of planners. A PDDL file, the domain, describes what the robot can do:

- A predicate is a kind of fact that can be true or false: `(in red_cube box)` is true when the red cube is in the box. A word that starts with `?` is a parameter, which stands for any object: `(holding ?o)` is true when the gripper of the robot holds the object `?o`.
- An action is a step that the planner can choose, for example `pick`. Its precondition must be true before the step, and its effect says which facts the step makes true or false.
- The goal is the list of facts that must be true at the end: `(in red_cube box)`.

The domain does not move the robot. Two parts of your C++ code connect it to the robot:

- An observer tells if a predicate is true now. It reads the beliefs of the robot, never the truth.
- A binding gives the skills that do an action: `pick` is `Approach`, `Reach`, `Grasp`, then `Approach` again.

![The planner reads the domain, the goal and the state from the observers. It finds a plan. The bindings run the skills of each action. The camera updates the beliefs, and the observers read them. If a step fails, the planner plans again.](images/planner-loop.svg)

The [glossary](../reference/glossary.md#-planning) defines these words, and [The PDDL planner](../concepts/08-pddl-planner.md) explains the choices of RobotIK.

## ▶ 1. Run the planned scenario

Run the scenario `pick_and_place_pddl` with `--trace`:

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/PickAndPlace/scenarios/pick_and_place_pddl.scenario.yaml --trace
```

```text
  0 s  Detect(red_cube)  SUCCEEDED  (0.01 s)
  0.02 s  Approach(red_cube)  SUCCEEDED  (2.37 s)
  2.4 s  Reach(red_cube)  SUCCEEDED  (0.5 s)
  2.91 s  Grasp(red_cube)  SUCCEEDED  (0.01 s)
  2.93 s  Approach(red_cube)  SUCCEEDED  (0.49 s)
  3.43 s  Transit(box)  SUCCEEDED  (1.02 s)
  4.46 s  Approach(box)  SUCCEEDED  (0.49 s)
  4.96 s  Release  SUCCEEDED  (0.01 s)
  plan 0 at 0 s (start): solved (detect red_cube) (pick red_cube) (place red_cube box)
[PASS] controller.success  (controller.success = 1)
[PASS] (inside red_cube box)  ((inside red_cube box) = 1)
...
[PASS] (== planner.replans 0)  (planner.replans = 0)
...
pick_and_place_pddl: 1/1 runs passed
```

The line `plan 0` gives the plan: three actions, `detect`, `pick` and `place`. The lines above it are the skills of these actions, in order. `pick` gives four skill lines, because its binding has four skills.

## 📄 2. Read the domain

`demos/PickAndPlace/scenarios/pick_and_place.domain.pddl`:

```lisp
(define (domain pick_and_place)
  (:requirements :strips :typing :negative-preconditions)

  (:types
    graspable bin - object
    cube - graspable)

  (:predicates
    (seen ?o - object)                 ; observed by the camera at least once
    (holding ?o - graspable)           ; held by the suction gripper
    (hand_empty)                       ; the gripper holds nothing
    (in ?o - graspable ?b - bin))      ; resting inside the bin

  ; Look at the object: refines its position in the beliefs.
  (:action detect
    :parameters (?o - object)
    :precondition (not (seen ?o))
    :effect (seen ?o))

  ; Approach, reach, grasp, lift.
  (:action pick
    :parameters (?o - graspable)
    :precondition (and (seen ?o) (hand_empty))
    :effect (and (holding ?o) (not (hand_empty))))

  ; Carry above the bin and release. The bin does not move: its position in
  ; the world file is enough, as in the behavior tree.
  (:action place
    :parameters (?o - graspable ?b - bin)
    :precondition (holding ?o)
    :effect (and (in ?o ?b) (hand_empty) (not (holding ?o)))))
```

Read the plan of step 1 with this domain. At the start, the robot has not seen the cube. `pick` needs `(seen red_cube)`, so the plan starts with `detect`. After `pick`, the gripper holds the cube, and `place` can make `(in red_cube box)` true: this is the goal.

The `?o` and `?b` are parameters. The planner gives them the objects of the world. An object of the world has a `kind`, which is its PDDL type. In the world file of the demo:

```yaml
    - id: red_cube
      type: prop
      kind: cube                # type of the PDDL planner (scenarios/*.domain.pddl)
    - id: box
      type: prop
      kind: bin
```

An entity without a `kind` is not an object of the plan.

## 📝 3. Read the scenario

`demos/PickAndPlace/scenarios/pick_and_place_pddl.scenario.yaml` (shortened):

```yaml
scenario:
  id: pick_and_place_pddl
  world: worlds/pick_place_cell.world.yaml
  seed: 42

  controller:
    planner:
      domain: scenarios/pick_and_place.domain.pddl
      goal:
        - (in red_cube box)

  # A test of the plan, not of the camera: the true cube pose stands in for
  # the detector, the same in robotik-run and in robotik-sim.
  perception: { fidelity: truth }   # the simulator gives the poses: no camera picture

  timeout: 60

  assertions:
    - controller.success
    - (inside red_cube box)
    - (== (holding gripper) 0)
    - { condition: (== (collision_count robot) 0), phase: always }
    - (== planner.replans 0)
    - (< time 30)
```

The `controller` is a `planner` instead of a `behavior_tree`. Its goal is a list of PDDL facts.

`perception: { fidelity: truth }` gives the robot the true position of the cube instead of the detections of its camera: this tutorial tests the plan, not the camera. The simulator then draws no camera picture, and the run is the same in `robotik-run` and in the window of `robotik-sim`. The run report says it (`perception truth`), so a reader of the report knows that perception was not tested. To find the cube with the camera, see [See and grasp](09-see-and-grasp.md).

The assertions read the truth. `(in red_cube box)` is what the robot believes. `(inside red_cube box)` is what is true in the simulated world. If the camera is wrong, the plan can succeed and the assertion can still fail.

The same is true for the two `holding`. They have the same name, but they do not read the same thing:

- In the domain, `(holding ?o)` takes an object. It is a belief: the robot thinks that its gripper holds `?o`. An observer of the C++ code tells the planner if it is true.
- In the assertion, `(holding gripper)` takes the gripper, the actuator named `gripper` in the world file. It is a query on the truth: it is 1 while the gripper of the simulated world holds something. `(== (holding gripper) 0)` checks that the gripper is empty at the end of the run.

The [queries of the assertions](../reference/04-scenario-file.md#-conditions) are not the predicates of a domain, even when a name is the same.

## 🔭 4. Read the observers and the bindings

`demos/PickAndPlace/src/PickPlacePlanning.cpp` gives an observer to each predicate, and a binding to the actions that need several skills:

```cpp
// --- State, from the beliefs only --------------------------------------
p_domain.observe("seen", robotik::observers::isSeen);
p_domain.observe("holding", robotik::observers::isHolding);
p_domain.observe("hand_empty", robotik::observers::isHandEmpty);
p_domain.observe("in", isIn);

// --- Actions, as skills of PickPlaceScenario -----------------------------
// detect needs no line: it runs the skill of the same name.
p_domain.bind(
    "pick",
    { "Approach({0})", "Reach({0})", "Grasp({0})", "Approach({0})" });
p_domain.bind("place", { "Transit({1})", "Approach({1})", "Release" });
```

The first three observers come with RobotIK, in `robotik::observers`. `isSeen` answers yes when the robot saw the object. `isHolding` and `isHandEmpty` read the gripper. The fourth one belongs to the demo:

```cpp
static robotik::Truth isIn(robotik::CellContext const& p_context,
                           robotik::Args p_args)
{
    robotik::WorldObject const* object = p_context.beliefs.find(p_args[0]);
    bool const lost =
        object != nullptr &&
        robotik::heldObject(robotik::onlyRobot(p_context)) != p_args[0] &&
        (!observed(*object) ||
         (p_context.time - object->seen).value() > FRESH_BELIEF);
    return lost ? robotik::Truth::Unknown
                : robotik::observers::isInside(p_context, p_args);
}
```

An observer receives a `CellContext`: the beliefs, the time and the robots of the cell, read only. It has no robot to command, as the planner decides for the whole cell; `onlyRobot(p_context)` gives the robot of a cell that has one. `isIn` first asks if the robot saw the object in the last 0.5 s (`FRESH_BELIEF`). When it did not, the answer is `Unknown`, and unknown is not false: the object may still be in the bin. When it did, the ready-made observer `isInside` compares the two positions.

An action without a binding runs the skill that has its name and its parameters: `(detect red_cube)` runs `Detect(red_cube)`. The other two actions give a list of skills, played in order.

In a binding, `{0}` is the first parameter of the action and `{1}` the second one. For `(place red_cube box)`, `Transit({1})` is the skill `Transit(box)`.

The scenario logic of the demo calls this function in its `setup`, with `p_mission.planning()`. The skills come from the same scenario logic: they are registered as in [tutorial 6](06-skills-and-a-behavior-tree.md).

## 💥 5. Break the camera, and see the new plans

The scenario `pick_and_place_pddl_faults` is the same mission, with faults. The camera stops at 0 s, starts again at 1 s, and stops for good at 3 s:

```yaml
  controller:
    planner:
      domain: scenarios/pick_and_place.domain.pddl
      goal:
        - (in red_cube box)
      replan: { max: 5, delay: 0.5 }

  faults:
    - { at: 0.0, resource: wrist_camera, action: disable }
    - { at: 1.0, resource: wrist_camera, action: restore }
    - { at: 3.0, resource: wrist_camera, action: disable }
```

`replan` allows five new plans, with 0.5 s of simulated time between two plans. Run it:

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/PickAndPlace/scenarios/pick_and_place_pddl_faults.scenario.yaml --trace
```

```text
  0 s  Detect(red_cube)  FAILED (unavailable: wrist_camera)  (0 s)
  0.51 s  Detect(red_cube)  FAILED (unavailable: wrist_camera)  (0 s)
  1.02 s  Approach(red_cube)  SUCCEEDED  (2.37 s)
  ...
  6.01 s  Release  SUCCEEDED  (0.01 s)
  plan 0 at 0 s (start): solved (detect red_cube) (pick red_cube) (place red_cube box)
  plan 1 at 0.51 s (1. (detect red_cube): skill Detect(red_cube) FAILED (unavailable: wrist_camera)): solved (detect red_cube) (pick red_cube) (place red_cube box)
  plan 2 at 1.02 s (1. (detect red_cube): skill Detect(red_cube) FAILED (unavailable: wrist_camera)): solved (pick red_cube) (place red_cube box)
[PASS] controller.success  (controller.success = 1)
[PASS] (inside red_cube box)  ((inside red_cube box) = 1)
...
[PASS] (>= planner.replans 1)  (planner.replans = 2)
```

Read the three plans:

1. At 0 s, the robot has not seen the cube. The plan starts with `detect`. `Detect` fails, because its resource `wrist_camera` is not available.
2. 0.5 s later, the planner makes a new plan from the beliefs. The camera is still down: same plan, same failure.
3. At 1.02 s, the camera works again, and it has already seen the cube. Now `(seen red_cube)` is true, so the new plan has no `detect`.

At 3 s the camera stops again, while the arm moves to the cube. The robot continues with the position that it saw before, and the cube ends in the box.

You did not write any code for these failures. The tree of tutorial 6 needs a node for each failure that you expect. The planner makes a new plan from what the robot believes now.

## 👀 6. Watch it in the simulator

Start the simulator and choose **Demos → Pick and place → PDDL planner**. Press **Play**, and look at the **Planner** panel of the **Mission** workspace. It shows each plan, the step that runs, and why the planner made a new plan ([debugging the planner](../reference/06-pddl-planner.md#-debugging)).

## 🔗 Next

The planner and the skills of this tutorial read the beliefs of the robot. The next tutorial shows where these beliefs come from: the camera, the detector, and their errors.

Every key of `controller.planner`, the metrics of the planner and how to debug a plan: [The PDDL planner: reference](../reference/06-pddl-planner.md). The same planner with two arms: [Dual arm](../case-studies/dual-arm.md).

Next: [See and grasp](09-see-and-grasp.md).
