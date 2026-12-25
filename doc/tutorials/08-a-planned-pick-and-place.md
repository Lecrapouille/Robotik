# 🧠 A planned pick and place

[⏫ Tutorials](README.md)

In [tutorial 6](06-skills-and-a-behavior-tree.md), a behavior tree gave the order of the skills. You wrote this order yourself. When the mission changes, or when a step fails, you must write a new tree. A planner finds the order itself: you give it the result that you want (the goal), and it chooses the actions that make the goal true.

In this tutorial you read and run the planned scenario of the PickAndPlace demo. An arm with a camera and a suction gripper (a vacuum cup that holds a part by suction) puts a red cube in a box. The scenario gives no tree, only the goal "the red cube is in the box". Then a camera fault breaks a step, and the planner makes a new plan.

## 📖 The words of the planner

RobotIK uses PDDL, a standard language of planners. A PDDL file, the domain, describes what the robot can do:

- A predicate is a kind of fact that can be true or false: `(in red_cube box)` is true when the red cube is in the box. A word that starts with `?` is a parameter, which stands for any object: `(holding ?o)` is true when the gripper of the robot holds the object `?o`.
- An action is a step that the planner can choose, for example `pick`. Its precondition must be true before the step, and its effect says which facts the step makes true or false.
- The goal is the list of facts that must be true at the end: `(in red_cube box)`.
- The problem gives the objects, the facts that are true now, and the goal. A planner reads a domain and a problem, and finds a plan. RobotIK writes the problem for you before each plan ([step 4](#-4-read-the-problem-that-robotik-writes)).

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
  0.02 s  Approach(red_cube)  SUCCEEDED  (1.84 s)
  1.87 s  Reach(red_cube)  SUCCEEDED  (1.08 s)
  2.96 s  Grasp(red_cube)  SUCCEEDED  (0.01 s)
  2.98 s  Approach(red_cube)  SUCCEEDED  (0.67 s)
  3.66 s  Transit(box)  SUCCEEDED  (1.31 s)
  4.98 s  Approach(box)  SUCCEEDED  (1.15 s)
  6.14 s  Release  SUCCEEDED  (0.01 s)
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

The domain is the list of what the robot can do, written for the planner. It has a header, the types of the objects, the predicates (the kinds of facts) and the actions. `demos/PickAndPlace/scenarios/pick_and_place.domain.pddl`:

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

### 🏷 The header, the types and the predicates

`(define (domain pick_and_place)` gives the name of the domain. The problem names the domain that it uses with this name. `:requirements` lists the parts of PDDL that the file uses: `:strips` for actions made of preconditions and effects, `:typing` for the types of the objects, and `:negative-preconditions` for a `not` in a precondition (in `detect`).

`graspable bin - object` says that a graspable and a bin are two kinds of objects. `cube - graspable` says that a cube is a graspable. So an action that takes a `graspable` accepts a cube, and an action that takes a `bin` does not.

Each line of `:predicates` is a kind of fact. `(in ?o - graspable ?b - bin)` is a fact about a graspable and a bin. The text after `;` is a comment. A predicate says nothing about the robot: the observers of the C++ code tell if a fact is true ([step 5](#-5-read-the-observers-and-the-bindings)).

### 🎯 An action: pick

Here is the action `pick` again:

```lisp
  (:action pick
    :parameters (?o - graspable)
    :precondition (and (seen ?o) (hand_empty))
    :effect (and (holding ?o) (not (hand_empty))))
```

- `:parameters` gives the object that the action works on. The planner tries each graspable of the problem as `?o`. Here there is one: `red_cube`.
- `:precondition` is what must be true before the action. `(seen ?o)`: the robot knows where the object is, else its arm has no place to go. `(hand_empty)`: the gripper cannot take a second object. If a precondition is false, the planner does not choose the action at this point of the plan.
- `:effect` is what the action changes. `(holding ?o)` becomes true, and `(not (hand_empty))` makes `(hand_empty)` false. The other facts do not change: after `pick`, `(seen red_cube)` is still true. So an effect lists only the changes.

The preconditions and the effects are all that the planner knows of an action. They are enough to find the order: an effect of an action makes true a precondition of the next one. You never write "pick before place". `place` needs `(holding ?o)`, and only `pick` makes it true, so the planner puts `pick` first.

The effects are also a promise. After the skills of `pick`, RobotIK reads the observers again. If the beliefs do not show `(holding red_cube)` (the cube slipped), the step failed, and the planner makes a new plan from what is true now (`verify` in [the reference](../reference/06-pddl-planner.md)).

### 🔗 How the planner chains the actions

At the start, the robot has not seen the cube and holds nothing: only `(hand_empty)` is true. Each action changes these facts:

| After | Action | The facts that are true |
|-------|--------|-------------------------|
| the start | — | `(hand_empty)` |
| step 1 | `(detect red_cube)` | `(hand_empty)` `(seen red_cube)` |
| step 2 | `(pick red_cube)` | `(seen red_cube)` `(holding red_cube)` |
| step 3 | `(place red_cube box)` | `(seen red_cube)` `(hand_empty)` `(in red_cube box)` |

After step 3, `(in red_cube box)` is true: this is the goal. `pick` needs `(seen red_cube)`, so the plan starts with `detect`. `detect` needs `(not (seen ?o))`: the planner does not look again at an object that the robot has already seen. [Step 6](#-6-break-the-camera-and-see-the-new-plans) shows a plan without `detect` for this reason.

The planner gives the parameters `?o` and `?b` the objects of the problem. These objects come from the world: an entity with a `kind` is an object, and its `kind` is its PDDL type. In the world file of the demo:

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

## 🧩 4. Read the problem that RobotIK writes

A planner needs a problem as well as a domain. In most PDDL tools you write the problem file by hand. RobotIK writes it for you before each plan, from three sources. Here is the problem of the first plan of step 1:

```lisp
; Generated by RobotIK from the world, the scenario and the beliefs.
(define (problem pick_and_place_pddl)
  (:domain pick_and_place)
  (:objects
    red_cube - cube
    box - bin
  )
  (:init
    ; observed on the beliefs
    (hand_empty)
  )
  (:goal (and
    (in red_cube box)
  ))
)
```

- `:objects` comes from the world file: each entity with a `kind` is an object, and its `kind` is its type. The robot and its tools have no `kind`, so the planner cannot name them.
- `:init` comes from the observers. RobotIK asks each observer about each fact, and writes the facts that are true now. Here the robot has not seen the cube and holds nothing, so only `(hand_empty)` is true. A fact that is not in `:init` is false. The key `facts` of the scenario adds facts that never change ([reference](../reference/06-pddl-planner.md)).
- `:goal` comes from the key `goal` of the scenario.

Before a new plan, RobotIK asks the observers again and writes a new problem. This is how the plan 2 of step 6 starts from `(seen red_cube)`. To read the problem of each plan in the simulator, open **Plugin → Files → Planner**.

## 🔭 5. Read the observers and the bindings

`demos/PickAndPlace/src/PickPlacePlanning.cpp` gives an observer to each predicate and a binding to each action. Here is the observer of `seen`, and the three bindings:

```cpp
p_domain.observe("seen",
                 [](CellContext const& p_context, Args p_args)
                 {
                     robotik::WorldObject const* object =
                         p_context.beliefs.find(p_args[0]);
                     return robotik::truth(object != nullptr &&
                                           observed(*object));
                 });

// --- Actions, as skills of PickPlaceLogic -----------------------------
p_domain.bind("detect", { "Detect({0})" });
p_domain.bind(
    "pick",
    { "Approach({0})", "Reach({0})", "Grasp({0})", "Approach({0})" });
p_domain.bind("place", { "Transit({1})", "Approach({1})", "Release" });
```

The observer receives a `CellContext`: the beliefs, the time and the robots of the cell, read only. It has no robot to command, as the planner decides for the whole cell; `onlyRobot(p_context)` gives the robot of a cell that has one. It looks for the object in `beliefs`, the beliefs of the robot. If the robot has no belief about the object, the fact is false.

In a binding, `{0}` is the first parameter of the action and `{1}` the second one. For `(place red_cube box)`, `Transit({1})` is the skill `Transit(box)`.

The scenario logic of the demo calls this function in its `setup`, with `p_mission.planning()`. The skills come from the same scenario logic: they are registered as in [tutorial 6](06-skills-and-a-behavior-tree.md).

## 💥 6. Break the camera, and see the new plans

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
  0 s  Detect(red_cube)  FAILED (unavailable: robot.wrist_camera)  (0 s)
  0.51 s  Detect(red_cube)  FAILED (unavailable: robot.wrist_camera)  (0 s)
  1.03 s  Approach(red_cube)  SUCCEEDED  (1.84 s)
  ...
  7.17 s  Release  SUCCEEDED  (0.01 s)
  plan 0 at 0 s (start): solved (detect red_cube) (pick red_cube) (place red_cube box)
  plan 1 at 0.51 s (1. (detect red_cube): skill Detect(red_cube) FAILED (unavailable: robot.wrist_camera)): solved (detect red_cube) (pick red_cube) (place red_cube box)
  plan 2 at 1.03 s (1. (detect red_cube): skill Detect(red_cube) FAILED (unavailable: robot.wrist_camera)): solved (pick red_cube) (place red_cube box)
[PASS] controller.success  (controller.success = 1)
[PASS] (inside red_cube box)  ((inside red_cube box) = 1)
...
[PASS] (>= planner.replans 1)  (planner.replans = 2)
```

Read the three plans:

1. At 0 s, the robot has not seen the cube. The plan starts with `detect`. `Detect` fails, because its resource `wrist_camera` is not available.
2. 0.5 s later, the planner makes a new plan from the beliefs. The camera is still down: same plan, same failure.
3. At 1.03 s, the camera works again, and it has already seen the cube. Now `(seen red_cube)` is true, so the new plan has no `detect`.

At 3 s the camera stops again, while the arm moves to the cube. The robot continues with the position that it saw before, and the cube ends in the box.

You did not write any code for these failures. The tree of tutorial 6 needs a node for each failure that you expect. The planner makes a new plan from what the robot believes now.

## 👀 7. Watch it in the simulator

Start the simulator and choose **Demos → Pick and place → PDDL planner**. Press **Play**, and look at the **Planner** panel of the **Mission** workspace. It shows each plan, the step that runs, and why the planner made a new plan ([debugging the planner](../reference/06-pddl-planner.md#-debugging)).

## 🔗 Next

The planner and the skills of this tutorial read the beliefs of the robot. The next tutorial shows where these beliefs come from: the camera, the detector, and their errors.

Every key of `controller.planner`, the metrics of the planner and how to debug a plan: [The PDDL planner: reference](../reference/06-pddl-planner.md). The same planner with two arms: [Dual arm](../case-studies/dual-arm.md).

Next: [See and grasp](09-see-and-grasp.md).
