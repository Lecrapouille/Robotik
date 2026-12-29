# 📦 Pick and place

[⏫ Case studies](README.md)

A red cube lies on a table, and a blue box waits in front of the arm. The arm has a camera on its wrist and a vacuum cup at its end. Its job sounds short: find the cube, take it, drop it in the box. Then the camera goes dark at the start of the run, comes back after one second, and goes dark again while the arm goes down to the cube. Does the cube still end up in the box? This is the reference demo: it uses perception, skills, a behavior tree or a PDDL planner, faults and an experiment, so read it first to see the architecture from end to end. [Video](https://youtu.be/MuWdpaLvGoU?si=qjJWl1kZFv4DRHOo).

![The arm grasps the red cube with its vacuum cup, at 2.95 s; the blue box is in front.](images/pick-and-place.png)

## ▶ Watch it

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/PickAndPlace/scenarios/pick_and_place_faults.scenario.yaml --trace
```

The trace shows the camera fault, then the skills one after the other:

```text
  0.99 s  Detect(red_cube)  FAILED (unavailable: robot.wrist_camera)  (0 s)
  1.01 s  Detect(red_cube)  SUCCEEDED  (0.01 s)
  1.03 s  Approach(red_cube)  SUCCEEDED  (1.84 s)
  2.88 s  Reach(red_cube)  SUCCEEDED  (1.08 s)
  3.97 s  Grasp(red_cube)  SUCCEEDED  (0.01 s)
  3.99 s  Approach(red_cube)  SUCCEEDED  (0.67 s)
  4.67 s  Transit(box)  SUCCEEDED  (1.33 s)
  6.01 s  Approach(box)  SUCCEEDED  (1.15 s)
  7.17 s  Release  SUCCEEDED  (0.01 s)
  7.19 s  Home  SUCCEEDED  (1.84 s)
[PASS] controller.success  (controller.success = 1)
[PASS] (inside red_cube box)  ((inside red_cube box) = 1)
[PASS] (== (holding gripper) 0)  ((holding gripper) = 0)
[PASS] (== (collision_count robot) 0)  ((collision_count robot) = 0)
[PASS] (< time 30)  (time = 9.05)
```

For one second, `Detect` fails at each step: the camera is a resource, and a skill cannot run on a resource that is down. The tree tries again (`UntilSuccess`) and sees the cube as soon as the camera is back. The second fault, at 3 s, comes after the detection: the arm goes on with what it believes, and never needs the camera again.

## 🔍 How it works

![The skills of one pick and place, in order.](images/pick-and-place-chain.svg)

The arm moves in two ways ([MoveJ and MoveL](../reference/glossary.md#-robot)). `Approach` from far and `Transit` are joint moves: fast, and the cup follows a curve. When the cup is already above or below its goal (less than 1 cm apart horizontally), `ApproachSkill` uses a straight line instead: the descent onto the cube (`Reach`), the lift after the grasp, and the descent into the box. A curve there could hit the cube or the walls of the box. The parameter `ApproachSkill::Path` (`Joint`, `Linear`, `Auto`) changes this choice; `Auto` is the default.

The assertions judge the result, not the trajectory: the cube is in the box, the gripper holds nothing, the arm touched nothing at any step, and the run took less than 30 s. [Design a scenario](../guides/design-a-scenario.md) builds this scenario from its question, key by key.

The scenario says `perception: { fidelity: truth }`, so the true cube position replaces the camera in every host, and the report says `perception truth`. `pick_and_place_vision.scenario.yaml` is the same tree with `sensed`: the GPU draws the image and the colour detector (`ColorDetector`) finds the cube, in `robotik-sim` or `robotik-sim --headless` ([Simulated and real sensors](../concepts/12-simulated-and-real-sensors.md)). [See and grasp](../tutorials/09-see-and-grasp.md) follows this chain from the camera to the grasp.

The same task runs with four controllers, in the menus of the simulator:

| Controller | Scenario | What you write |
|------------|----------|----------------|
| Behavior tree | `pick_and_place`, `pick_and_place_faults` | the order of the skills (`pick_and_place.bt.yaml`) |
| PDDL planner | `pick_and_place_pddl`, `pick_and_place_pddl_faults` | only the goal `(in red_cube box)` and a domain (`pick_and_place.domain.pddl`); with the camera down, the executor plans again until it can go on ([A planned pick and place](../tutorials/08-a-planned-pick-and-place.md)) |
| PA-BT | `pick_and_place_pabt` | the same goal, no search: the tree grows from the goal ([Without search](../concepts/08-pddl-planner.md#-without-search-a-tree-grown-from-the-goal-pa-bt)) |
| Role | `pick_and_place_role` | what the robot is for; the GRAFCET, a short tree and the planner become its ways to work ([Recipes](../concepts/13-roles.md#-recipes-when-somebody-knows-the-way)) |

`src/PickPlacePlanning.cpp` reads the state of the planner from the beliefs and binds each PDDL action to the same skills as the tree.

## 🧪 Try this

The experiment plays four cases with three seeds each: the nominal run, a wider area for the cube, the `rigid` physics (the cube is a free body that falls into the box), and a camera down at start. 12 runs, in about 7 s:

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/PickAndPlace/experiments/pick_and_place.experiment.yaml --report pick.json
```

```text
[PASS] rigid                    seed=13     controller succeeded at 8.04 s (perception truth) (physics rigid)  time=8.04  (collision_count robot)=0  (distance red_cube box)=0.0151395
[PASS] camera_down_at_start     seed=11     controller succeeded at 9.54 s (perception truth)  time=9.54  (collision_count robot)=0  (distance red_cube box)=0.0149
...
pick_and_place_experiment: 12/12 runs passed
```

With the camera down for 1.5 s at the start, the arm finishes 1.5 s later: the faults cost time, not the task. Now make the camera never come back: remove the `restore` line of `pick_and_place_faults` (on the copy in `build/`). The tree tries 1000 times, gives up at 20 s, and the cube stays on the table ([Design a scenario](../guides/design-a-scenario.md#-8-run-it-and-read-the-verdict) shows the output). Then open the simulator, inject a fault on `wrist_camera` from the **Resources** panel during the run, and watch the tree wait.

## 📁 Files

`demos/PickAndPlace/`:

- `worlds/pick_place_cell.world.yaml`: the arm, its camera, the vacuum cup and four stored tools, the cube (at a random place), the box;
- `scenarios/pick_and_place.scenario.yaml`: the nominal run; `pick_and_place_faults.scenario.yaml`: the camera fails twice;
- `scenarios/pick_and_place.bt.yaml`: the tree (`UntilSuccess` around `Detect` waits for the camera);
- `scenarios/pick_and_place.domain.pddl`: the domain of the planner;
- `experiments/pick_and_place.experiment.yaml`: the four cases;
- `src/`: `ColorDetector` (perception), the skills, `PickPlaceScenario`, `PickPlacePlanning`.

## 🔗 See also

- [Pick and place RL](pick-and-place-rl.md): the same cell as a learning environment.
- [Inject a fault and recover from it](../guides/recover-from-a-fault.md): make a tree react to a fault.
- [The behavior tree file](../reference/05-behavior-tree-file.md): the nodes of `pick_and_place.bt.yaml`.
