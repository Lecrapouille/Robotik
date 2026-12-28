# ☕ Humanoid serves coffee

[⏫ Case studies](README.md)

The LimX walks to the kitchen island, takes one cup to each table and returns to the rug. MuJoCo simulates the balance of the humanoid. The plugin places each cup on a virtual tray and moves it with the pelvis. A successful delivery tests the mission and the walk. It gives no evidence that a hand can grasp a cup.

![The robot leaves the island with the espresso. The yellow cup stays on the counter.](images/humanoid-coffee.png)

- [Reproduce the run](#-reproduce-the-run)
- [Read the plan](#-read-the-plan)
- [Follow the behavior tree](#-follow-the-behavior-tree)
- [Follow one control cycle](#-follow-one-control-cycle)
- [Walk to a service position](#-walk-to-a-service-position)
- [How the simulated grasp works](#-how-the-simulated-grasp-works)
- [Check the result](#-check-the-result)
- [Diagnose a failed run](#-diagnose-a-failed-run)
- [Change the mission](#-change-the-mission)
- [What would have to change on a real robot](#-what-would-have-to-change-on-a-real-robot)

## ▶ Reproduce the run

Run these commands from the repository root. The [walk in a circle](humanoid-walk.md) uses the same build.

```bash
make robotik_humanoid_walk robotik-run robotik-sim
bin=build/linux-gcc-debug/bin
package=build/linux-gcc-debug/lib/robotik/plugins/HumanoidWalk
scenes="$package/scenarios"
"$bin/robotik-sim" "$scenes/house.scenario.yaml"
```

Press Space to start. Open the planner panel to see the current step. Watch the orange cup during the first turn away from the island. The arms swing with the gait while the cup stays in front of the pelvis.

For a repeatable comparison, run the same mission without the viewer.

```bash
"$bin/robotik-run" "$scenes/house.scenario.yaml" --trace --report /tmp/doc-coffee.json
```

The [serve_coffee scenario](../../demos/HumanoidWalk/scenarios/serve_coffee.scenario.yaml) uses seed 1 and a 125 s timeout. The trace below shows the skill start times in simulated seconds. The durations include the final turn and the wait at each stop.

```text
  0 s  Stand  SUCCEEDED  (0.999 s)
  1 s  WalkTo(counter)  SUCCEEDED  (7.996 s)
  8.997 s  PickUp(espresso, counter)  SUCCEEDED  (0.5 s)
  9.498 s  WalkTo(table2)  SUCCEEDED  (13.343 s)
  22.842 s  Place(espresso, table2)  SUCCEEDED  (0.499 s)
  23.342 s  WalkTo(counter)  SUCCEEDED  (12.777 s)
  36.12 s  PickUp(coffee, counter)  SUCCEEDED  (0.5 s)
  36.621 s  WalkTo(table1)  SUCCEEDED  (8.297 s)
  44.919 s  Place(coffee, table1)  SUCCEEDED  (0.5 s)
  45.42 s  WalkTo(station)  SUCCEEDED  (16.772 s)
```

This run took 62.2 s of simulated time. The order and durations are examples from one build. The goal permits either delivery order. The robot returns to the station once both cups are on their tables. Replay starts a new episode with both cups at the counter.

### Which files control the result?

| File | Responsibility |
|---|---|
| [plugin.yaml](../../demos/HumanoidWalk/plugin.yaml) and [Plugin.cpp](../../demos/HumanoidWalk/src/Plugin.cpp) | Register the scenarios, choose the view and advance the simulation clock. |
| [house.world.yaml](../../demos/HumanoidWalk/worlds/house.world.yaml) | Set the robot pose, object names, shapes, locations and PDDL types. |
| [serve_coffee.scenario.yaml](../../demos/HumanoidWalk/scenarios/serve_coffee.scenario.yaml) | Choose the controller, facts, goals, simulation settings and acceptance criteria. |
| [cafe.domain.pddl](../../demos/HumanoidWalk/scenarios/cafe.domain.pddl) | Define the actions available to Kairos and their symbolic effects. |
| [WalkLogic.cpp](../../demos/HumanoidWalk/src/WalkLogic.cpp) | Configure MuJoCo, register skills, load the room and collect measurements. |
| [Cafe.cpp](../../demos/HumanoidWalk/src/Cafe.cpp) | Register observers and bindings, control the walk, request transfers and move the props. |
| [LimxWalk.hpp](../../demos/common/LimxWalk.hpp) | Hold the starting pose, process the sensors and run the trained network. Shared by the demos: any plugin with the pack `robotik.limx` can make the LimX walk. |

The look comes from the asset pack `robotik.house` in [data/house](../../demos/HumanoidWalk/data/house/pack.yaml): [the furnished room](../../demos/HumanoidWalk/data/house/house.urdf) and one mug for [coffee](../../demos/HumanoidWalk/data/house/coffee.urdf) and for [espresso](../../demos/HumanoidWalk/data/house/espresso.urdf). Each URDF has one glTF mesh and no collision. The world places the room as a fixed `body`, so the robot walks through the furniture. The scenario parameter `cup_looks` names the mug of each cup, and `Cafe::setup` hangs that model on the cup prop: the mug moves with the prop. These looks are data of the world: a view draws them, and a headless run never reads the meshes.

## 📜 Read the plan

PDDL is the Planning Domain Definition Language. A domain describes what an action requires and how it changes the state. A problem supplies the objects, initial facts and goal. RobotIK constructs the problem from the world, the scenario and the current beliefs.

### The initial state and goal

The world assigns `kind: place` to `station`, `counter`, `table1` and `table2`. It assigns `kind: cup` to `coffee` and `espresso`. The tray has no PDDL type. The predicate `empty` represents its available capacity.

At time zero the planner can use the nominal layout before the first observation. Both cups start on the counter. The robot faces along world +X on the rug. The tray is empty. The robot still needs to complete `Stand`.

The scenario supplies this part of the problem.

```yaml
  controller:
    planner:
      domain: scenarios/cafe.domain.pddl
      search: eager-lama
      verify: observed
      facts:
        - (surface counter)
        - (surface table1)
        - (surface table2)
      goal:
        - (on coffee table1)
        - (on espresso table2)
        - (at station)
```

The three goals must hold together. Their order in YAML does not specify the order of the visits. The `surface` facts permit pickup and placement at the counter and the tables. The station is a walking destination only.

### How Kairos actions become skills

[WalkLogic::setup](../../demos/HumanoidWalk/src/WalkLogic.cpp) registers `Stand`. [Cafe::setup](../../demos/HumanoidWalk/src/Cafe.cpp) registers one `WalkTo` per stop and two transfer skills per cup and service surface. A binding substitutes action arguments into the registered skill name. The first argument has index zero.

| Action | Required state | Predicted change | Binding |
|---|---|---|---|
| `stand` | The robot is not ready. | Set `ready`. | `Stand` |
| `walk from to` | Ready, at `from` and away from `to`. | Clear `at from`. Set `at to` and `visited to`. | `WalkTo({1})` |
| `pickup cup place` | Ready, at a surface, cup on it, tray empty. | Set `holding cup`. Clear `on cup place` and `empty`. | `PickUp({0}, {1})` |
| `place cup place` | Ready, at a surface, holding that cup. | Set `on cup place` and `empty`. Clear `holding cup`. | `Place({0}, {1})` |

For example, `(walk counter table2)` becomes `WalkTo(table2)`. The source matters to the planner. The skill computes the direction from the current base estimate.

After `(pickup espresso counter)`, the predicted state lacks `empty`. Kairos must include a placement before the next pickup. The [single delivery](../../demos/HumanoidWalk/scenarios/serve_coffee.scenario.yaml) uses the same domain and leaves the espresso at the counter.

The domain describes neither distances nor action durations. It assumes a direct path between every pair of stops. `eager-lama` selects a search strategy. It gives no guarantee of the shortest walk or the fastest service.

### How the planner discovers the current state

An observer reads the robot state or its beliefs and returns true, false or unknown. The PDDL effects predict what should happen. The observers determine what the robot can confirm.

| Predicate | Source and test |
|---|---|
| `(ready)` | The initial posture timer has elapsed and the drive has no recorded fault. |
| `(at p)` | The estimated pelvis is within 0.22 m horizontally and 0.24 rad of the required heading. |
| `(visited p)` | A successful `WalkTo(p)` recorded the visit during this episode. It remains true after departure. |
| `(surface p)` | Static fact from the scenario. |
| `(holding c)` | The measured cup centre is less than 0.06 m from the holder in the pelvis frame. |
| `(empty)` | All cups must be known to be outside the holder. A missing observation can leave the result unknown. |
| `(on c p)` | The estimated cup centre is less than 0.20 m horizontally and 0.02 m vertically from the service point. |

With one robot, the beliefs store object positions in the base frame. The `on` observer transforms the cup into world coordinates with the estimated base pose. The holding test can use the cup position directly.

`localization: truth` supplies the exact simulated base pose. `perception: { fidelity: truth }` supplies the cup and furniture positions even when the robot faces away. The window, the lighting and occlusion have no effect on these observations.

## 🌳 Follow the behavior tree

A behavior tree (BT) runs actions over successive control cycles. A running action keeps its place in the tree. A successful action lets a sequence continue. A failed action stops that sequence.

### Two ways to obtain the tree

| Scenarios | Source of the tree | End of a walk |
|---|---|---|
| [walk_circle](../../demos/HumanoidWalk/scenarios/walk_circle.scenario.yaml) | BlackThorn loads [walk_circle.bt.yaml](../../demos/HumanoidWalk/scenarios/walk_circle.bt.yaml). Its sequence calls `Stand` and then `Walk`. | `Walk` runs for the configured duration. Zero means no time limit. |
| `serve_coffee` | Kairos finds a plan. [PlanExecutor::compile](../../src/RobotIK/Autonomy/Planning/PlanExecutor.cpp) builds a BlackThorn tree in memory. | `WalkTo` checks the destination, heading and settling time. |

Editing `walk_circle.bt.yaml` changes the walk in a circle. To change the service, edit the planner goal or the domain. The service has no `.bt.yaml` file.

### One generated subtree

The diagram expands step 3 of the recorded plan. It shows the control flow and omits the other steps.

```text
Sequence  Plan
  ├─ 1  stand
  ├─ 2  walk station counter
  ├─ 3  pickup espresso counter
  │     Selector
  │       ├─ Done already?
  │       └─ Sequence  Do
  │            ├─ PickUp(espresso, counter)
  │            └─ Check effects
  ├─ 4  walk counter table2
  └─ …
```

1. The selector checks whether all effects already hold. For pickup, the robot must hold the espresso, the counter must no longer support it and the tray must be occupied.
2. If any effect is false or unknown, the selector tries `Do`. The action node requests the skill from the scheduler.
3. The scheduler grants the exclusive `body` resource. The skill returns `RUNNING` during the transfer and waits for confirmation.
4. After the skill succeeds, `Check` compares the positive and negative effects with the observations. A failed check can trigger a new plan.

`verify: observed` requires a known result for each checked effect. For each argument with an object belief, its observation time must be at least the step start time. Predicates without object arguments, such as `ready`, have no object timestamp to check. Skipping a step requires all its effects to be known and satisfied. The goal is strict too: when the plan ends, a goal that the beliefs cannot tell is "not confirmed", and the planner tries again.

After the tree succeeds, the executor checks the goal again. A known contradiction requests a new plan. An unknown final goal alone does not trigger a retry. The two independent geometry assertions still evaluate the actual cup positions.

The executor allows independent actions to overlap by default. [PlanGraph.cpp](../../src/RobotIK/Autonomy/Planning/PlanGraph.cpp) accounts for both symbolic dependencies and exclusive resources. Every skill of the service reserves `body`. The plan therefore runs as a chain. Balance control continues during each transfer.

For the general mechanism, see [Skills and behavior trees](../concepts/07-skills-and-behavior-trees.md) and [The PDDL planner](../concepts/08-pddl-planner.md).

## 🔁 Follow one control cycle

The plugin advances MuJoCo in 1 ms steps. The network runs once every 10 physics steps. Both use simulated time. The frame rate of the viewer does not determine the policy period.

| Order | Operation | What changes |
|---|---|---|
| 1 | [Mission::step](../../src/RobotIK/Mission/Mission.cpp) | Apply faults, tick the controller, then update the skill scheduler. |
| 2 | Active skill | `Stand` commands the default posture. `WalkTo` or `Transfer` updates the shared drive. |
| 3 | Robot team | Apply joint commands, advance physics and read the sensors. |
| 4 | [SimulatedMission::afterMove](../../src/RobotIK/Simulation/Package/SimulatedMission.cpp) | Refresh the object beliefs from the simulated poses. |
| 5 | `WalkLogic::act` | After startup, run the drive with zero speed if no skill ran it this cycle. |
| 6 | `WalkLogic::simulate` | Move the tray and any carried or released cup in the scene. |
| 7 | `WalkLogic::observe` | Measure the true pelvis pose for statistics. |

A position written in step 6 becomes visible to the perception mock on a later cycle. The skill waits for that feedback. It cannot confirm a pickup by reading the request it just issued.

### Why the policy keeps running

`Stand` holds the default joint angles for one second. Its completion test measures elapsed time. It does not measure foot support or predict future stability.

The [LimX policy](../../demos/common/LimxWalk.hpp) reads the inertial measurement unit (IMU), joint encoders, velocity command and previous network outputs. Each observation contains 102 values.

| Input | Values |
|---|---:|
| Angular velocity and gravity direction in the IMU frame | 6 |
| Forward speed, lateral speed and yaw rate | 3 |
| Joint offsets from the default pose | 31 |
| Joint velocities | 31 |
| Previous actions | 31 |

The first sample fills all five history slots. Later samples replace the oldest one. The network receives 510 values and returns 31 actions. Each target angle equals the default angle plus the scaled action. The joint controllers apply the gains from `data/limx/hu_d04/walk.yaml`, generated by [prepare_assets.py](../../demos/HumanoidWalk/prepare_assets.py).

The drive limits the three commands to ±0.5 m/s, ±0.3 m/s and ±0.5 rad/s. The network controls the arms as well as the legs. It has no input for cup weight.

The active skill owns the joints. `WalkTo` calls the drive with the previous command, then computes the next one. `Cafe::balance` covers gaps between actions. The `m_driven` flag prevents a second update in the same cycle. The history and the inference clock survive the change from walking to transferring. A zero speed command still allows the policy to move joints for balance.

## 🚶 Walk to a service position

The [world](../../demos/HumanoidWalk/worlds/house.world.yaml) uses metres and radians, with Z up. The horizontal position refers to the pelvis. The stop lies 0.64 m behind the surface centre along the local X axis. The robot faces along that axis. For a surface at `(x, y)` with yaw `a`, the stop is `(x − 0.64 cos(a), y − 0.64 sin(a))`.

| Place | Surface or marker centre (X, Y) | Robot stop (X, Y) | Final yaw | Cup centre Z |
|---|---|---|---|---|
| `station` | (−1, −1) | (−1, −1) | 0 | No service |
| `counter` | (−1, 1.64) | (−1, 1) | π/2 | 1.03 m |
| `table1` | (1.64, 1) | (1, 1) | 0 | 0.83 m |
| `table2` | (1.64, −1) | (1, −1) | 0 | 0.83 m |

The station uses the marker centre without the offset. The initial heading points towards `table2`. The first turn towards the counter is approximately 90 degrees.

### The three phases of WalkTo

The controller recomputes distance and bearing from the estimated pose. It wraps angular errors to the shortest turn. The controller uses position feedback for steering. It assumes an unobstructed path.

| Phase | Command and transition |
|---|---|
| `Turn` | Turn towards the stop. Enter `Advance` when the absolute bearing error falls below 0.10 rad. |
| `Advance` | Move forward only below 0.35 rad of bearing error. For distance `d` in metres, command `min(0.45, 1.05 × d)` m/s. Continue steering. |
| `Face` | Enter within 0.145 m, even during the first turn. Stop advancing and turn to the service heading. Return to `Turn` if the distance exceeds 0.22 m. |

The yaw command equals twice the relevant angular error, limited to ±0.48 rad/s. The lateral command stays zero. In `Face`, the controller requests zero speed below 0.14 rad of error. It requires 0.45 s within the heading tolerance and distance limit. A new heading error resets the timer. The timer measures alignment. It does not check foot velocity.

The `at` observer permits a larger heading error of 0.24 rad during service. A successful arrival records the visit and the two errors. Each walk has a 38 s limit. There is no map, obstacle sensor, path search or detour. The robot can cross a visual obstacle if you put one on its path.

## ☕ How the simulated grasp works

The LimX model has no articulated fingers. The central trick is to move the cup prop in the simulation. The skill asks for a transfer, the simulation moves the cup, and the next observations confirm its position.

### From counter to tray

1. `PickUp(espresso, counter)` starts an instance of `Cafe::Transfer`. It checks the drive and the service pose on each tick.
2. On the first tick it resolves the cup name in the beliefs. It keeps the index and checks the name again before use.
3. It requires the espresso to be on the counter. It sets `m_carry` to the cup name. This is a command to the simulation.
4. `Cafe::simulate` reads the true pelvis pose from the runtime. It transforms the holder point into the world and writes the prop pose.
5. The next observations put the cup near the holder in the pelvis frame. The skill can succeed after 0.5 s. It fails after 1.5 s without confirmation.
6. The executor verifies `(holding espresso)`, `(not (on espresso counter))` and `(not (empty))`. The next walk can then start.

The cup changes position in one simulation update. The half-second delay is a wait for confirmation. There is no hand trajectory, inverse kinematics, suction, weld or contact force.

### During transport

Let `B` be the true pelvis pose. Multiplication by `B` rotates a local point and translates it into the world. The following local coordinates are in metres.

```text
tray centre = B × (0.24, 0, 0.1075)
cup centre  = B × (0.32, 0, 0.19)
```

Both props copy the pelvis rotation. The tray is 0.025 m thick. Its top is at local Z = 0.120 m. The 0.14 m cup has its bottom at the same height. Its centre sits 8 cm forward of the tray centre.

The simulation writes the carried pose every step. The motion therefore follows pelvis tilt and bounce exactly. A cup cannot slide because of acceleration or fall from the tray under gravity. `WalkTo` checks the observed cup identity and holder distance every tick. A missing belief or a displaced cup can trigger `cup_lost`. The carry check requires a previous observation but does not check its age. A frozen measurement can therefore mask a lost cup. This check detects a discrepancy in the model or perception. It cannot establish physical grip strength.

### From tray to table

`Place(espresso, table2)` requires the cup at the holder. It clears `m_carry`, records the cup in `m_release` and selects the stop in `m_drop`.

The simulation writes the cup once at the surface centre with an upright orientation. It clears `m_drop` and stops moving the cup. The target height equals the surface centre height plus half its thickness plus 0.07 m. For `table2` this gives `0.72 + 0.04 + 0.07 = 0.83 m`. The same confirmation timer applies.

The drawn saucer is part of the room mesh. It does not change the support height. The transfer always uses the same point on each surface. Two cups released on one table would overlap. The domain limits tray capacity but has no table capacity predicate.

## ✅ Check the result

The [scenario assertions](../../demos/HumanoidWalk/scenarios/serve_coffee.scenario.yaml) judge the run. The plugin publishes measurements. These values came from the seed 1 run above.

| Check | Requirement | Observed |
|---|---|---|
| Controller | Successful plan and final goal check | Success |
| `humanoid.height_min` | Above 0.70 m throughout the run | 0.882371 m |
| `navigation.fault` | No recorded drive fault | 0 |
| `navigation.visited` | Three distinct service stops, excluding the station | 3 |
| `navigation.arrival_error` | Largest horizontal error at successful arrival below 0.22 m | 0.139824 m |
| `navigation.heading_error` | Largest absolute yaw error at successful arrival below 0.24 rad | 0.139526 rad |
| `(on coffee table1)` and `(on espresso table2)` | Both props on the required tables at the end | Both true |

The arrival metrics cover successful stops only. They do not measure error along the path. A zero maximum before the first arrival says nothing about success. `humanoid.distance` accumulates horizontal pelvis movement. `humanoid.turns` uses the absolute net yaw change in turns. Opposite turns can cancel.

### Why on appears twice

The PDDL goal and the final assertion use the same spelling. They read different data.

- The planner calls the `on` observer in [Cafe.cpp](../../demos/HumanoidWalk/src/Cafe.cpp). It compares the estimated cup centre with a service point.
- The assertion calls the `on` query in [RoboticCell.cpp](../../src/RobotIK/Simulation/Cell/RoboticCell.cpp). It reads the actual prop geometry. The cup centre must lie over the table footprint. The cup bottom must be within 5 mm of the top.

For example, a cup 10 mm above the ideal point can satisfy the observer and fail the assertion. Both checks use geometric approximations. Neither measures contact forces. The station return is a planner goal. The scenario has no separate assertion for the true final pelvis pose.

### Read the report

Open `/tmp/doc-coffee.json` and inspect `runs[0]`. The `planner.plans` array records each search, its cause, its result and the proposed steps. `planner.replans` counts later searches. The example has one plan, ten steps and zero replans. The trace gives individual skill times. The report stores the assertions and their measured values separately from the plan.

The planner also publishes `planner.plans`, `planner.replans`, `planner.steps` and `planner.done` as numeric mission metrics. In the JSON planner summary, `plans` is an array. The scenario does not require exactly one plan.

## 🐞 Diagnose a failed run

Find the first failed skill or effect in `--trace`. A later message about an unsolvable problem can hide the original cause.

| Failure | First check |
|---|---|
| `no_imu_reading` or `fallen` | Check the IMU and the gravity direction in the pelvis frame. The drive requests damping when IMU data is invalid or the gravity Z component exceeds −0.5. |
| `missed_stop` | Check the 38 s walk limit, the approach point and the requested heading. |
| `balance_lost` or `out_of_reach` | Check the drive state and the `at` tolerances during the transfer. |
| `missing_cup` | Check the object name, the belief and the source position. A pickup needs a cup on the surface. A placement needs one on the tray. |
| `transfer_failed` | Check whether the simulation moved the same prop and whether the robot observed its destination within 1.5 s. |
| `cup_lost` | Check the selected cup and the 6 cm holder tolerance during the walk. |
| Effect not observed | Inspect the observation times of the effect arguments. An old estimate can have plausible coordinates. |
| Plan succeeded but the run failed | Read the failed YAML assertion. Check the actual geometry and the recorded minimum height. |

On tree failure the executor halts the tree and cancels skills. The [default settings](../../include/RobotIK/Autonomy/Planning/PlannerSpec.hpp) allow three new searches, each after a 0.5 s simulated delay. A new search uses the current beliefs. It does not restore a previous physical pose or undo a transfer. The drive fault persists until reset.

A robot between stops may satisfy no `at` predicate. Every `walk` requires a known starting stop. The planner then has no applicable walk to recover. A new search also cannot repair a missing IMU.

### Reproduce a sensor fault

Use a temporary copy of the built package. This experiment intentionally fails. Run it in the shell where you set `bin` and `package`.

```bash
tmp=$(mktemp -d)
cp -a "$package" "$tmp/"
file="$tmp/HumanoidWalk/scenarios/serve_coffee.scenario.yaml"
sed -i '/^  timeout:/i\  faults:\n    - { at: 2.0, resource: imu, action: disable }' "$file"
"$bin/robotik-run" "$file" --trace --report "$tmp/fault.json"
```

The expected exit code is 2. The trace identifies the failed skill.

```text
  1 s  WalkTo(counter)  FAILED (failed: no_imu_reading)  The IMU gives no valid reading  (1.002 s)
```

The next searches at 2.504 s, 3.005 s and 3.506 s found no plan. The normal scenario remains unchanged. Exit code 1 indicates a load error. Exit code 0 indicates a passing run.

## 🧪 Change the mission

Edit the sources under `demos/HumanoidWalk`. Run `make robotik_humanoid_walk` after each change. The hosts read the package under `build/`.

- **Change the delivery order.** The current goal leaves the order free. To require a particular order, express the dependency in the domain. Reordering the goal lines gives no guarantee.
- **Serve one table.** In [serve_coffee](../../demos/HumanoidWalk/scenarios/serve_coffee.scenario.yaml), keep one `on` goal and its assertion, plus `(at station)`. Change the visit count to 2. The other cup stays on the counter.
- **Move a table.** Change the pose and yaw in [house.world.yaml](../../demos/HumanoidWalk/worlds/house.world.yaml). Recompute the stop. Check every straight segment and turn. Move the matching legs, chair and saucer in the room mesh (`data/house/house.glb`).
- **Add a table.** Give the prop `kind: place` and add a `surface` fact. Update the goal, the visit count and the geometry assertion. The plugin registers the skills at setup. Keep `station` for the rug.
- **Change the cups.** Keep the 0.14 m height unless you also change the holder and release offsets. For another mug, add its URDF and glTF file to the pack `robotik.house`, then name the model in `cup_looks` of the scenario. A cup without a look shows its box.

## 👁 Find the cups with the camera

In `serve_coffee`, the robot reads the true cup positions: `perception: { fidelity: truth }`. [serve_coffee_vision](../../demos/HumanoidWalk/scenarios/serve_coffee_vision.scenario.yaml) keeps the places at `truth` and makes the two cups `sensed`: the head camera must find them.

```yaml
perception:
  fidelity: truth
  frame: world          # the robot walks: its beliefs stay in the room
  tracking: { smallest_size: 40 }   # a doubt per cup, a confidence that it is there
  overrides: { coffee: sensed, espresso: sensed }
```

The camera is the RealSense of the head, as Reception has it: the world takes `use: robotik.limx.hu_d04_01_head_camera` from the robot file of the pack, and changes only the tilt (0.55 rad further down), the size (640 × 360 pixels) and the rate (10 Hz). Three stages turn a picture into beliefs (`Cafe::addEyes`):

1. `vision::YoloxDetector` ([demos/common/YoloxDetector.hpp](../../demos/common/YoloxDetector.hpp)) finds the boxes of kind `cup`, with the network `robotik.limx.object_detector`. Reception uses the same class and network for `person`.
2. `CupColours` names a cup by the hue of its glaze (`parameters.cup_colours`). The content of a mug cannot be seen; its colour can.
3. `DepthEstimator` gives the 3D point. It is a point of the front of the mug, a few centimetres from its centre.

The beliefs then track each cup ([Track the objects](../reference/04-scenario-file.md#-track-the-objects)): a detection must fit the doubt of the belief, and a cup the camera should see but does not loses its confidence slowly. `(confirmed coffee)` says that the robot is sure of the cup, not that it saw it once, and `(located coffee)` that it knows where well enough to walk to it. YOLOX nano misses a cup smaller than about 40 px: at 2 m the mug is 30 px wide, and a miss there is no evidence (`smallest_size: 40`). The cups are of kind `cup` in the world: when `CupColours` cannot name a mug, the detection `cup` still updates the mug that fits it best. With a glaze colour that matches no mug, `find_object` still finds the espresso by its class.

What changes in the mission:

| Part | `serve_coffee` | `serve_coffee_vision` |
|---|---|---|
| Domain | [cafe.domain.pddl](../../demos/HumanoidWalk/scenarios/cafe.domain.pddl) | [cafe_vision.domain.pddl](../../demos/HumanoidWalk/scenarios/cafe_vision.domain.pddl): `(expected ?c ?p)` facts, and an `inspect` action whose effect `(on ?c ?p)` holds only when the camera sees the cup there |
| First plan | the layout is accepted before the first step | a sensed cup is unknown until it is seen: the plan starts with `inspect` |
| `holding`, `empty` | the geometry of the beliefs | what the robot took (the tray has no sensor), as a vacuum cup knows its label |
| Cup on the tray | the mock writes its position | the belief follows the tray (`BeliefSource::Carried`) |
| Cup put down | the mock writes its position | an expected place (a prior) until the camera sees it there, in 3 s at most |

The planner skips a step whose effects are already observed: the camera sees both cups while the robot walks to the counter, so the two `inspect` steps take no time. The assertions check that the camera did the work: `vision.cup_sightings`, `(belief_error cup)` with `unknown: skip` (no answer before the first sight), `(confirmed cup)` and `(located cup)` at the end, and `(== track.losses 0)`: no cup lost on the way.

### Search a cup that is not where it was told

The place in `(expected ?c ?p)` is a hint. When `Inspect` does not see the cup there, it fails with `cup_not_seen` and writes two memories in the beliefs: `looked_<cup>_<place>` (the robot looked there) and `doubt_<cup>` (the hint was wrong). The domain reads them as `(looked ?c ?p)` and `(doubt ?c)`. `inspect` needs `(not (looked ?c ?p))`, and a second action, `search`, needs `(doubt ?c)`: it looks on a surface not looked at yet. Each failure gives a new plan, until the camera sees the cup or no surface is left. When the camera sees the cup on another surface during an inspection, the step fails at once with `cup_elsewhere`: the robot does not wait 4 s for a cup it already sees. The beliefs take the first detection of a cup never seen before, wherever it is: a prior is not a sighting.

| Scenario | What happens | What the assertions check |
|---|---|---|
| [find_moved](../../demos/HumanoidWalk/scenarios/find_moved.scenario.yaml) | A person moves the espresso from the counter to table2 at 3 s (story action `move_cup`). The robot looks at the counter, then table1, then finds it on table2 and serves it. | success, `(> planner.replans 0)`, `(memory doubt_espresso)`, `(confirmed espresso)`, `(located espresso)` |
| [find_missing](../../demos/HumanoidWalk/scenarios/find_missing.scenario.yaml) | A person takes the espresso away (`to: away`). The robot looks on the three surfaces, then no plan is left. | failure, the three `looked_*` memories, `(confirmed espresso)` and `(located espresso)` stay 0 |

### Which cup is on this table?

In the scenarios above, the goal names the cup and the robot looks for its place. [clear_table](../../demos/HumanoidWalk/scenarios/clear_table.scenario.yaml) asks the opposite question. The goal gives the place, and the robot must find the cup:

```yaml
goal: (and (now (on ?c table2)) (on ?c table1))
```

The robot saw no cup yet, so `(on espresso table2)` and `(on coffee table2)` are unknown. One line of [Cafe.cpp](../../demos/HumanoidWalk/src/Cafe.cpp) says how to know: `domain.look("on", "(watched {1})")`. The planner finds the way to `(watched table2)`: walk there, then `watch`, which looks at the surface for 3 s without a cup in mind. The camera sees the espresso, and the goal is about this cup from then on ([Which object](../concepts/08-pddl-planner.md#-the-cup-that-is-on-table-2-which-object)):

```text
  goal (now (on ?c table2)) and (on ?c table1) at 0 s: look: (watched table2) reached (9.623 s)
  goal (on espresso table1) at 9.623 s: plan reached (11.638 s)
```

Why not `(at table2)`? The robot is there as soon as it stops, before the camera had the time to see. The goal of `look` must be true once the robot has seen, not when it can see.

The planner does not replan when a belief changes during a step: the skill that watches the surface ends its step (`cup_elsewhere`), and the planner replans on that failure. This keeps one place for the decision, the skill that looks. The story action `move_cup: { cup, to }` belongs to the café logic (`SimulatedMission::addStoryAction`): it moves the truth only, and the robot learns it with its camera.

The pictures need a GPU: run these scenarios with `robotik-sim` (`--headless` draws offscreen). `robotik-run` refuses them with an explicit message.

## 🚧 What would have to change on a real robot?

| Current assumption | Required change |
|---|---|
| Fixed, known service positions and clear paths | Add localization, obstacle observations and a path follower behind `WalkTo`. Provide a recovery action for stops between destinations. |
| Exact positions from the simulator | `serve_coffee_vision` finds the cups with the camera and tracks them with a doubt and a confidence; `find_moved` searches a cup that a person moved. Still to do: a search that also looks under and behind things, not only on the known surfaces. |
| A rigid visual tray with no payload | Model its mount, mass and inertia. Simulate cup contact, friction and tipping. Validate the gait under load. |
| Direct writes to cup poses | Replace `Transfer` with reach, grasp, lift and release skills. Verify the grasp from sensors and measure the final cup pose. |
| One network commands all joints | Define who controls the arms during manipulation. Validate balance through the handover and the return to walking. |
| One drop point per surface | Add free placement slots and occupancy predicates before serving multiple cups at a table. |

Changing `physics.fidelity` alone cannot provide these capabilities. The [simulation hook](../../demos/HumanoidWalk/src/Cafe.cpp) explicitly moves the props. The LimX model has no fingers. A physical implementation needs a compatible robot, a manipulation controller and new observations for `holding`, `empty` and `on`.
