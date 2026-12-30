# 🦾 Dual arm

[⏫ Case studies](README.md)

Two arms work side by side, and nobody tells them who does what, or when. In the first cell, a belt brings red and blue parts; the left arm sorts the red ones, the right arm the blue ones. In the second cell, one arm carries a tray of four glasses from below while the other arm draws a target on it with a drill, as the tray moves. There is no behavior tree: the scenario gives a goal, and the PDDL planner writes one plan for both arms. The executor then runs at the same time the steps that do not depend on each other ([Steps that run together](../concepts/08-pddl-planner.md#-steps-that-run-together)). The two arms share one physics, one scheduler and their beliefs ([Several robots](../reference/02-world-file.md#-several-robots)).

![The conveyor cell at 6 s: the belt brings the parts, and each arm takes the parts of its lane to its bin.](images/dual-arm-conveyor.png) ![The tray cell at 15 s: the left arm carries the tray with four glasses from below, the right arm draws on it with the drill.](images/dual-arm-tray.png)

## ▶ Watch it

```bash
make robotik_dual_arm
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/DualArm/scenarios/conveyor.scenario.yaml --trace
```

| Scenario | What happens |
|----------|--------------|
| `conveyor` | A conveyor of two lanes brings four parts from its infeed table (out of reach) to the end stop of each lane; each arm takes the parts of its lane and drops them in its bin, then waits over its pick zone for the next part. The belt brings the next part while an arm carries the last one |
| `conveyor_jam` | The conveyor scenario, but the story jams the belt for 3 s while it carries the first part (`jam: 3`, a keyword this plugin adds to the story). The plan does not change: the run ends 3 s later, at 20.46 s |
| `tray` | The left arm holds a tray with four glasses **from below**, its cup pointing up, carries it to another stand and puts it down; the right arm, on a pedestal, feels the tray with a drill and its force sensor, and draws a target between the glasses **while the tray moves**. A temporal domain (durative actions) |

## 🔍 How it works

**Conveyor.** One plan of 12 steps; the times show the overlap:

```text
  0 s  Convey(p4, feeder, zone_right)  SUCCEEDED  (2.56 s)
  2.57 s  right.Hover(p4)  SUCCEEDED  (1.18 s)
  2.57 s  Convey(p3, feeder, zone_left)  SUCCEEDED  (2.91 s)
  3.76 s  right.Reach(p4)  SUCCEEDED  (0.77 s)
  4.54 s  right.Grasp(p4)  SUCCEEDED  (0.01 s)
  4.56 s  right.Hover(p4)  SUCCEEDED  (0.82 s)
  5.39 s  right.Over(bin_right)  SUCCEEDED  (1.77 s)
  5.49 s  left.Hover(p3)  SUCCEEDED  (1.18 s)
  5.49 s  Convey(p2, feeder, zone_right)  SUCCEEDED  (2.91 s)
  6.68 s  left.Reach(p3)  SUCCEEDED  (0.77 s)
  7.17 s  right.Release  SUCCEEDED  (0.01 s)
  7.19 s  right.Ready(zone_right)  SUCCEEDED  (1.77 s)
  ...
  8.97 s  right.Hover(p2)  SUCCEEDED  (0.34 s)
  ...
[PASS] (> dual_arm.overlap 2)  (dual_arm.overlap = 8.83)
[PASS] (< time 20)  (time = 17.46)
```

- **The belt.** The conveyor is a fixed body (`robotik.dual_arm.conveyor`, a model of the plugin pack in `data/`). The belt is a device of the plugin with its resource `conveyor`: `Convey(part, feeder, zone)` pushes the part off the infeed table, across to the lane of the zone, and down the lane to its end stop. It holds the resource alone, so two conveys never overlap, and a fault on `conveyor` stops the belt.
- **Waiting at the right place.** `place` ends with `Ready(zone)`: the arm comes back over its pick zone, at the height it takes the next part from. The part arrives under the cup (`right.Ready(zone_right)` runs during `Convey(p2, …)`), so the next `Hover` takes 0.34 s instead of 1.18 s. The zone is a parameter of `place` in the domain, bound by the static fact `(reaches arm zone)`.

**Tray.** The plan holds the tray during the drilling: `drill` needs the tray `in_motion` over all its duration, a token `carry` adds at its start and removes at its end. The carry motion ends at 25.53 s; the executor keeps the tray held until the drill is done (30.11 s), then lowers it.

```text
  0 s  left.Approach(tray)  SUCCEEDED  (2.5 s)
  2.51 s  left.Reach(tray)  SUCCEEDED  (1 s)
  3.52 s  left.Grasp(tray)  SUCCEEDED  (0.01 s)
  3.54 s  left.Raise  SUCCEEDED  (1.99 s)
  5.54 s  left.Carry(pad_b)  SUCCEEDED  (19.99 s)
  5.54 s  right.Trace(tray)  SUCCEEDED  (24.55 s)
  30.11 s  left.Lower  SUCCEEDED  (1.99 s)
  32.11 s  left.Release  SUCCEEDED  (0.01 s)
  32.13 s  left.Retreat  SUCCEEDED  (1 s)
  plan 0 at 0 s (start): solved (lift left tray pad_a) (carry left tray pad_a pad_b) (drill right tray) (set_down left tray pad_b)
[PASS] (on tray stand_b)  ((on tray stand_b) = 1)
[PASS] (on g1 tray)  ((on g1 tray) = 1)
...
[PASS] (== (collision_count left) 0)  ((collision_count left) = 0)
[PASS] (== (collision_count right) 0)  ((collision_count right) = 0)
[PASS] (> dual_arm.contact 15)  (dual_arm.contact = 18.3)
[PASS] (> dual_arm.overlap 4)  (dual_arm.overlap = 19.99)
```

The tray, part by part:

- **One arm under, one arm above.** The stands (`robotik.dual_arm.stand`) have two rails, open toward the middle of the cell. The cup of the left arm points up: it slides between the rails under the tray (`Approach`), rises to 5 mm under its bottom face (`Reach`) and holds it there. The drill comes from above. The arms never meet.
- **Why so high.** With the tool pointing up, the wrist of the 6-axis arm bends at most 100°: the forearm must stay about horizontal, so the tray is at 0.80 m, near the full reach of the arm. With the tool pointing down, the forearm may rise at most 10° above horizontal: the drilling arm stands on a pedestal of 0.55 m.
- **Synchronized arms.** `Trace(tray)` draws its path **in the frame of the tool of the carrying arm**, read through `RobotContext::robots` (what that arm measures of itself), not through the camera. It comes 12 cm above the start of the path and goes down.
- **The contact is felt.** A force sensor measures the force on the spindle (`right_ft: { type: force_torque, link: drill_spindle }` on the drill). Read above the tray, it gives the weight of the tool (the tare). The drill goes down slowly until it feels 1 N more: the tray is there, wherever the beliefs put it. Then it follows the path at 6 cm/s and moves up or down to keep 5 N (an admittance). Over a path of about 19 s, it touches the tray 18.3 s.
- **The path is a file.** `scenarios/trajectories/drill_target.trajectory.yaml` draws a target in the frame of the tray: a line through the corridor between the glasses along x, a line through the other corridor along y, and a circle in the free middle of the 2 × 2 glasses. The body of the drill passes 3.3 cm from the nearest glass. Edit it to draw another path.
- **A still drill.** The spindle does not turn: a turning bit drags the tray, and its glasses, by friction. The arm joint group lists the six arm joints, so the spindle is not one of them.
- **Real glasses.** The cup is at the `rigid` physics level, so the tray and the glasses are free bodies of MuJoCo; `(on g1 tray)` with `phase: always` is a real contact at every step. `dual_arm.contact` counts the seconds the drill really touched the tray (`(touching right_drill tray)`).
- **Touching is the work.** `touches: [tray]` on the drill ([Tools](../reference/02-world-file.md#-tools)): its contacts with the tray are not collisions; a contact with a glass, a stand or the other arm is.
- **Gentle moves.** The tray moves along straight lines with a smooth profile (`PathSkill`). The arms have stiffer joint gains than the default: the gravity compensation of the drives does not know the 0.7 kg of the tray.
- **What is real, what is not.** Real (MuJoCo): the tray and the glasses (free bodies: gravity, contacts, friction), the arms (joints driven by their servos), the contact of the drill on the tray, the force it feels. Simplified: the cup holds by a weld that never slips (the `contact` fidelity does not exist yet), the drill removes no material and its spindle does not turn, and the beliefs are the true poses (`perception: { fidelity: truth }`, no camera detection).

## 🧪 Try this

Forbid the steps to run together: set `parallel: false` under `controller.planner` (on the copy of `conveyor.scenario.yaml` in `build/`). The plan is the same, but each step waits for the one before:

```text
[FAIL] (< time 20)  (time = 34.89)
[FAIL] default                  seed=42     controller succeeded at 34.89 s (perception truth)  time=34.89
         planner succeeded: 1 plan(s), 0 replan(s)
         FAIL (> dual_arm.overlap 2)  (dual_arm.overlap = 0, expected > 2, at 34.89 s)
         FAIL (< time 20)  (time = 34.89, expected < 20, at 34.89 s)
```

The same four parts take twice the time: 34.89 s instead of 17.46 s. No line of C++ says which steps can overlap: the executor finds it from what each action reads and changes in the domain, and from the resources of its skills.

## 📁 Files

`demos/DualArm/`:
- `worlds/conveyor_cell.world.yaml`, `worlds/tray_cell.world.yaml`;
- `data/`: the pack `robotik.dual_arm` (conveyor, stand, pedestal);
- `scenarios/trajectories/drill_target.trajectory.yaml` (the path of the drill);
- `scenarios/conveyor.domain.pddl` (classical), `scenarios/tray.domain.pddl` (temporal);
- `scenarios/conveyor_jam.scenario.yaml`: the belt jams, from the story;
- `src/ConveyorScenario.cpp`, `src/TrayScenario.cpp`: skills of each robot, observers, bindings, the story keyword `jam`; `src/Conveyor.cpp`: the belt; `src/TraySkills.cpp`: the skills of the tray. The skills that take and release a part come from the core ([`addGripperSkills`](../reference/api/skills.md#-skills-for-objects)).

## 🚧 Limits

The parts and glasses are boxes (the only free shape); the parts are given by the simulator (`perception: { fidelity: truth }`), as the plugin has no detector yet; the arms are the generic `robot_6axis`.

## 🔗 See also

- [The PDDL planner](../concepts/08-pddl-planner.md): steps that run together, temporal domains.
- [A planned pick and place](../tutorials/08-a-planned-pick-and-place.md): a goal instead of a tree, with one arm.
- [Cells and factories](../concepts/11-cells-and-factories.md): several cells joined by buffers.
