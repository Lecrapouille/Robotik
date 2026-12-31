# 🎓 Learn RobotIK through the demos

[⏫ RobotIK](../README.md)

An arm releases a red cube above a box. The arm returns home. Did the cube land inside? The controller can finish its work even if the cube falls beside the box. A scenario lets you test both outcomes separately.

Start with [PickAndPlace](#-run-your-first-scenario) to follow one decision from YAML to C++. If you already have a robot in mind, [choose a demo](#-choose-a-demo).

## ▶ Run your first scenario

After the [Linux debug build](../doc/tutorials/01-getting-started.md), open a terminal at the repository root. Keep the same terminal for the commands below. If you use another build directory, change `build`.

```bash
build=build/linux-gcc-debug
plugins="$build/lib/robotik/plugins"
pick="$plugins/PickAndPlace/scenarios"
"$build/bin/robotik-run" "$pick/pick_and_place.scenario.yaml" --trace
```

The exit code tells you where to start. Code `0` means all assertions passed. For `1`, check the file path and plugin build. For `2`, inspect the failed run.

Read the trace to see when the arm grasps the cube and when it releases it. Open the [scenario](PickAndPlace/scenarios/pick_and_place.scenario.yaml) beside the trace. Each assertion states a condition the run must satisfy.

| Assertion | What could go wrong? |
|---|---|
| `controller.success` | The arm could stop before it returns home. |
| `(inside red_cube box)` | The cube could fall beside the box. |
| `(== (holding gripper) 0)` | The gripper could still hold the cube inside the box. |
| `(== (collision_count robot) 0)` with `phase: always` | The arm could hit something on the way. |
| `(< time 30)` | The arm could finish too late. |

Why does the same file also say `timeout: 60`? The timeout limits the run. The assertion sets the deadline for success. A run that finishes in 35 simulated seconds misses the deadline.

To see where the cube lands, open the same scenario in the simulator. Press Space to start.

```bash
"$build/bin/robotik-sim" "$pick/pick_and_place.scenario.yaml"
```

## 🔎 Follow the arm from YAML to C++

A [plugin](../doc/reference/01-plugin.md) packages the C++ code and the files for a robot project. The build copies the files into `$plugins`. The links below open the sources. After a source change, run `make` before you repeat the test.

1. Find `pick_and_place` in [plugin.yaml](PickAndPlace/plugin.yaml). The entry gives the file that the simulator opens from its Demos menu.
2. Follow `world` in the scenario to [the cell](PickAndPlace/worlds/pick_place_cell.world.yaml). Find the cube and the box. This file describes where they start.
3. Follow `controller.behavior_tree` to [the behavior tree](PickAndPlace/scenarios/pick_and_place.bt.yaml). A sequence runs its children in order. The tree calls `Approach` twice with the same cube. Why?
4. Read [ApproachSkill::tick](PickAndPlace/src/PickPlaceSkills.cpp). The first approach brings the suction cup above the cube. After `Reach` and `Grasp`, the second approach lifts the cube. The skill compares the horizontal positions to decide whether to move vertically.

The tree decides when to use a skill. The skill decides how to move. The scenario judges the result.

## 🧪 Compare two runs

### 🧠 Who chooses the order of the actions?

```bash
"$build/bin/robotik-run" "$pick/pick_and_place_pddl.scenario.yaml" --trace
```

Compare the two traces. In the [planner scenario](PickAndPlace/scenarios/pick_and_place_pddl.scenario.yaml), the goal is `(in red_cube box)`. The planner chooses actions from a [PDDL domain](PickAndPlace/scenarios/pick_and_place.domain.pddl), a file that describes when each action applies and what it changes.

Both runs use the same world and seed. Both test `(inside red_cube box)` against the simulated world. The planner also has to finish without making a new plan (`planner.replans` must stay zero).

### 📷 Does the arm need a camera image?

The first run uses `fidelity: truth`. The simulator supplies the positions directly. Opening a window does not change that setting.

The [vision scenario](PickAndPlace/scenarios/pick_and_place_vision.scenario.yaml) uses `fidelity: sensed`. The detector needs images from the wrist camera. Use `robotik-sim` because `robotik-run` cannot draw those images.

```bash
"$build/bin/robotik-sim" "$pick/pick_and_place_vision.scenario.yaml"
```

To test recovery without drawing images, open the [fault scenario](PickAndPlace/scenarios/pick_and_place_faults.scenario.yaml). It disables the camera at the start, restores it after one second and disables it again at three seconds. Which action still needs the camera? Find `UntilSuccess` around `Detect` in the tree, then compare the fault times with the trace.

```bash
"$build/bin/robotik-run" "$pick/pick_and_place_faults.scenario.yaml" --trace
```

### 🚶 Can a failed skill pass a test?

In [Reception](Reception/README.md#-predict-the-next-command), a robot guides a visitor to a meeting room. Compare a visitor who stops with one who disappears.

```bash
escort="$plugins/Reception/scenarios/escort.scenario.yaml"
"$build/bin/robotik-run" "$escort" --input trouble=pause --trace
"$build/bin/robotik-run" "$escort" --input trouble=lost --trace
```

| Input | What the [scenario](Reception/scenarios/escort.scenario.yaml) requires |
|---|---|
| `pause` | The guide waits for more than one second. Both reach the room. |
| `lost` | `Guide` fails. The robot reports the loss and never announces arrival. |
| Both | `ReturnToDesk` succeeds and the robot returns to the desk. |

A visitor who stands still can remain visible. Read [EscortSkill::checkVisitor](Reception/src/Escort.cpp) to see when the robot waits. The [C++ tests](../tests/Plugin/TestEscort.cpp) examine individual speed commands. The scenario tests the whole visit.

## 🧭 Choose a demo

| Question | Where to start | What to look for |
|---|---|---|
| Can an arm release a part onto a full belt? | [FactoryLine](FactoryLine/README.md) | Compare [the station](FactoryLine/src/StationScenario.cpp) alone and on [the line](FactoryLine/factories/line.factory.yaml). Watch when the output count changes. |
| Why does a faster arm sometimes leave a machine idle? | [MachineTending](../doc/tutorials/10-find-the-bottleneck.md) | Compare the time between parts when the arm visits the machines in a different order. |
| When must two arms work together? | [DualArm](../doc/case-studies/dual-arm.md) | One arm must hold the tray while the other drills. Find the actions that must overlap. |
| Can the arm paint without moving the easel? | [Painter](../doc/case-studies/painter.md) | Compare the path of the brush with the objects that must stay still. |
| How does a robot stay on a line? | [LineFollower](LineFollower/scenarios/line_follower.scenario.yaml) | Follow the [camera measurements](LineFollower/src/Vision.cpp) into the [controller](LineFollower/src/LineFollowerScenario.cpp). Find the limit on the sideways error. |
| Can the base move sideways to help the arm reach? | [LineFollower grid](../doc/case-studies/holonomic-grid.md) | Find `grid_reach`. The arm is shorter than one metre. How does its tool travel 1.5 metres forward? |
| What if a child removes a toy from its box? | [TidyRoom](../doc/case-studies/tidy-room.md) | See when the robot resumes work after the room was tidy. |
| How can a walking robot serve coffee? | [HumanoidWalk](../doc/case-studies/humanoid-coffee.md) | Separate the planner's choice of destination from the learned control of the legs. |
| Can a small walking robot push a box? | [MicroDuck](../doc/case-studies/micro-duck.md) | Watch how contact with the box changes the walk. |
| How can a fly avoid an obstacle? | [FlyBrain](../doc/case-studies/fly-brain.md) | Start with the circuit of 13 neurons. Follow its output to the steering command. |

## 🔗 Build your own demo

For a smaller starting point, try [HelloWorld](../doc/case-studies/hello-world.md). The [tutorials](../doc/tutorials/README.md) also include Chatbot for dialogue, Webcam for a USB camera and Sorter for reasoning.

Start with [Your first plugin](../doc/tutorials/04-your-first-plugin.md). Write down one result you can measure in the world. Use [the scenario reference](../doc/reference/04-scenario-file.md) to express it as an assertion. Then choose a fault that could prevent the robot from reaching that result.
