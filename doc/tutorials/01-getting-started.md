# 🚀 Getting started

[⏫ Tutorials](README.md)

In this page you build RobotIK, watch a robot in the simulator, run the same scenario without a window, and break a test on purpose to see what a failure looks like. It takes about 20 minutes (most of it is compilation).

## 🔨 Build

The desktop version runs on Linux. If you want to try a demo before building RobotIK, see [the browser version](#-the-browser-version).

```bash
git clone https://github.com/Lecrapouille/RobotIK --recurse-submodules
cd RobotIK
make
```

The first `make` fetches the third parties with [MyMakefile](https://github.com/Lecrapouille/MyMakefile): Compages, BlackThorn, Dear ImGui, Kairos, MuJoCo, Pinocchio and the libraries of the plugins. It takes them at the commits written in `external/versions.lock`. It compiles MuJoCo and Pinocchio from their sources (`external/cmake/`), which takes a long time once.

If you want a faster first build, install MuJoCo and Pinocchio from conda-forge before `make`:

```bash
make forge
make
```

`make forge` puts them in `external/forge/` (no `sudo`). While this folder exists, `make` uses it in place of the sources. Remove the folder to build from the sources again. The versions of conda-forge are not the ones locked in `external/versions.lock`.

Use `make forge` when:

- the computer has little memory (less than 16 GB) or few cores, and the build from the sources is too slow;
- you want to try RobotIK quickly, without building MuJoCo and Pinocchio.

Keep the sources (the default) when:

- you need the exact versions of `external/versions.lock` (continuous integration, a bug to reproduce);
- you build the web page: it always uses the sources;
- you change MuJoCo or Pinocchio;
- the computer has no access to conda-forge.

Each `make` tells in color where MuJoCo and Pinocchio come from. When they come from the sources, the message also tells you that `make forge` exists.

You can change the origin at any time. For example, if you type `make`, then `make forge`, then `make`:

1. The first `make` compiles MuJoCo and Pinocchio from their sources, then RobotIK.
2. `make forge` installs MuJoCo and Pinocchio in `external/forge/`. It compiles nothing.
3. The second `make` sees `external/forge/` and uses it. It removes the object files of RobotIK and compiles RobotIK again, because the headers of Pinocchio are not the same. It does not use the MuJoCo and Pinocchio compiled from the sources, and it does not remove them.

If you remove `external/forge/`, the next `make` uses the sources again and compiles RobotIK again.

The compilation of one Pinocchio file can use up to 3 GB of memory. If too many jobs run at the same time, the computer swaps and stops responding. For this reason, `make` without `JOBS` finds the number of jobs itself: one job for each 2 GiB of memory, and never more jobs than there are cores. Pinocchio uses one job for each 3 GB of memory (`external/cmake/CMakeLists.txt`). For example, a computer with 16 cores and 16 GB of memory runs 7 jobs, and 4 jobs for Pinocchio. You do not need to give a number. Give one only if the computer still stops responding, or if you want to keep cores free:

```bash
make JOBS=4     # or make -j4
```

The `PLUGINS` variable of the root `Makefile` lists the plugins that `make` builds. MicroDuck and HumanoidWalk download their models and ONNX Runtime on the first build, so this build takes longer. To build only some plugins, give their list. `make` then builds only these plugins:

```bash
make PLUGINS="HelloWorld PickAndPlace"
```

After the build, the `build/linux-gcc-debug/` folder contains:

```text
📦 build/linux-gcc-debug/
┣ 📂 bin/
┃ ┣ 📄 robotik-sim      ⬅️ the 3D window
┃ ┗ 📄 robotik-run      ⬅️ the same, without window
┣ 📂 lib/
┃ ┣ 📄 librobotik-rt.so      ⬅️ the robot: joints, sensors, kinematics
┃ ┣ 📄 librobotik-core.so    ⬅️ the decisions: skills, trees, planner
┃ ┣ 📄 librobotik-simulation.so  ⬅️ physics, scenes, scenarios, plugins
┃ ┗ 📂 robotik/
┃   ┗ 📂 plugins/            ⬅️ one folder per plugin (demo), ready to run
┃     ┣ 📂 HelloWorld/
┃     ┣ 📂 PickAndPlace/
┃     ┗ ...
┗ 📂 share/
  ┗ 📂 robotik/
    ┗ 📂 packs/              ⬅️ the asset packs (a link to data/packs)
```

To build the tests in [the next tutorial](02-four-small-programs.md), run `make RobotIK-tests`. To build and run both test suites, use `make check`.

## 🌐 The browser version

[Open the simulator](https://lecrapouille.github.io/Robotik/robotik-sim.html) in a browser with WebGL 2. Try HelloWorld, Painter, PickAndPlace, DualArm or HumanoidWalk. FlyBrain uses its 13-neuron circuit only.

An address opens a scenario and starts it: `robotik-sim.html?scenario=serve_coffee&play`. The word after `scenario=` is the id of a scenario; `robotik-sim serve_coffee --play` does the same on the desktop. The humanoid finds its cups with [ideal eyes](../../demos/HumanoidWalk/README.md#-in-the-web-page) in the page, not with the neural network.

Use the Linux desktop version for MicroDuck, LineFollower, Reception and Webcam. The browser can replay [scripted conversations](../concepts/09-talking-to-the-robot.md) but cannot connect to a large language model (LLM).

To build the page yourself, install [Emscripten](https://emscripten.org) and type:

```bash
emmake make robotik-sim
```

The first build compiles MuJoCo, Pinocchio, Boost and Kairos for the browser (`external/cmake/`, the same recipe as the desktop). It takes some minutes.

## 👀 Watch a robot: the simulator

```bash
./build/linux-gcc-debug/bin/robotik-sim
```

Open **Help > Tutorials** (the **Demos** menu has the demos). Each entry is a plugin; each sub-entry is one of its scenarios. Choose **Hello world → 2. Move a joint**: the arm turns left and right for six seconds.

The **Mission** workspace is the one to watch a mission. Here is the Pick and place demo at 3 s, while the skill `Grasp(red_cube)` runs:

![The Mission workspace of the simulator: the execution graph with the behavior tree and its skills in the middle, the 3D scene and the resources on the right, the timeline of the skills below.](images/simulator-mission.png)

- In the middle, the **Execution graph** lists the nodes of the behavior tree (or the steps of the plan) with their skills. For each skill, it gives its state, its priority, the resources that it needs, and why it waits.
- On the right, the **3D scene** shows the robot, and the **Resources** panel tells which skill holds each resource: here `Grasp(red_cube)` holds the `gripper`.
- Below, the **Timeline** draws one bar per skill run.

A scenario without a tree and without a plan, such as **Hello world**, shows the 3D scene in the middle instead. This picture was made by the simulator itself:

```bash
./build/linux-gcc-debug/bin/robotik-sim build/linux-gcc-debug/lib/robotik/plugins/PickAndPlace/scenarios/pick_and_place.scenario.yaml --workspace mission --screenshot-ui mission.png --at 3
```

The **run bar** is the same in every workspace: play, step, the simulated time, the state of the run, replay, a compact speed selector, and the emergency stop when the scenario has a `Stop` skill. **Run options...** contains the seed, **Next seed and replay**, and continuous speed control. The **status bar** says what to look at: how many assertions pass, how many resources are in fault, and the item selected. Each is a link that opens the relevant editor in the current layout.

The interface uses charcoal surfaces and one amber accent, with a 14 px font and tight spacing so that tables show many rows. Status colours distinguish running, success and failure.

**Windows.** Every editor is available from the **Windows** menu, including Plugin, Files, Package details, Assets and the loaded plugin's own panels. Choose an editor to open it or bring its existing tab to the front. Close it with the tab's `x` (the only close button). Each editor has one window across all layout presets. Each preset remembers its own editors: what you open or move in Robot is still there when you come back from Mission.

**View → Tool path** draws the path of the frame `tool0` of each robot in the 3D view, a line of one colour per robot. The robot cameras do not see it.

**Layout** has two recovery actions. **Place open panels** keeps the open editors and returns them to the current preset's positions. **Restore recommended layout** restores that preset's default editors. The current positions, visibility and preset are saved in `~/.config/robotik/simulator.ini`. The first launch after this interface update starts with the new default layout.

**Selection.** A click on a skill, a resource, a robot or an object (in the Timeline, the Execution graph, the Resources or World model panel, a click in the 3D view, or a link of the Inspector) selects it in every panel, and the Timeline highlights its row. Selecting never commands the robot. The shared **Inspector** shows the selection the same way for every kind of item: its kind (SKILL, RESOURCE, ROBOT, OBJECT) with **Pin** and **Overview** beside it, its name and state, one sentence that says what it does now ("Waiting. busy: arm held by Approach(box)", "Free: no skill holds it", "Believed 33.9 mm from where it really is"), then a table of facts, all visible:

| Item | Facts |
|------|-------|
| Skill | robot, priority and whether it can be preempted, what it does when busy, its resources (shared or exclusive, free or held by whom), its preconditions (a false one in red), its last runs |
| Resource | held by, waited for by, needed by, its faults in this run |
| Robot | who drives it (MISSION or MANUAL), model, tool, skills now, a joint table (value and where it is between its limits) |
| Object | belief, truth, error, confidence, how often and when it was seen, size |

**Pin** keeps an item while you select others; **Overview** shows the run: robots, what runs, waits, failed, is in fault, the objects believed.

No workspace opens the Inspector at first: the first click on a name opens it, later clicks leave the focus where it is.

**Robot details.** The robot Inspector shows joint positions and active skills. Expand **Include inactive skills** to see the others. Its buttons open Joint controls, Teach Pendant or Plots without changing who drives the robot. With several robots, a list at the top of Joints chooses the robot that Joints, Teach Pendant and Cameras show. Joints say who drives (**Mission drives** or **Manual**; the tooltip of **Manual** explains it), then the tool position and the gripper on one line. Joint controls show positions first; **Show details** adds limits, velocity, acceleration, effort and jog controls. Plots start with one joint and one measurement. Choose joints in the plot itself and choose **All measurements** only when you need the four plots together.

**Camera in the scene.** When the robot has a camera, its picture (with the detections of the perception) sits in the bottom-right corner of a large 3D scene: no need for a Cameras panel to see what the robot sees. The inset is left out when the Cameras panel is shown (Autonomy) and when the scene is small (Mission). `<` and `>` change the camera, the cross hides it, **Camera** shows it again; the expand icon (or a double click on the picture) shows it large.

**Scene and execution graph.** The 3D scene is an editor that you can close, move, dock and expand like any other window. The **Execution graph** is the middle of Mission; open it from **Windows** in another layout. **List** (the default) shows each step of the plan, or each node of the behavior tree indented by depth, followed by its skills: their state, priority, resources and why they wait. **Graph** draws the same steps as boxes, with arrows to the steps that wait for them; independent steps share a column, and a tree reads from left to right. Click a skill to inspect it; drag the background to move the graph. When the controller is a GRAFCET, the Execution graph draws the GRAFCET instead: the active steps and running actions are in color, and the operator inputs are buttons above it (click: push button, right click: latch or release). The graph writes the priority and the resources after each skill (`p100  arm`). The list is also where you run a skill by hand: **Request** on an idle skill, **Cancel** on a running or waiting one. The skills that no step runs (`Home`, `Stop`…) are under **Other skills** at the end; without a plan or a tree, the list is all the skills.

**Resources.** One table: a box to tick, the resource, its state (free, shared, exclusive, or in fault with who made it and the time left), the skills that hold it and those that need it, and **Restore** on a resource in fault. Under it: tick resources, give a duration (ever: until you restore them) and press **Inject**; **Restore all** ends every fault. Then the faults that the scenario plans.

**Compact timeline.** The initial view follows the latest five simulated seconds. At startup it uses a shorter axis to keep early actions readable. **Hide unused** starts enabled: skills never requested do not take a row. Untick it to see all skills. **Whole run**, wheel zoom and panning remain available. Close **Timeline** with its tab's `x` when the scene needs more room.

**Events.** The tab next to the Timeline tells the run as dated lines: the skills that wait (and for what), start and end (succeeded after 0.5 s, failed and why, cancelled), the resources that fall in fault and come back, the plans and their steps, the failures of the tree, the verdicts of the assertions. The same line repeated (a skill refused at each step) is one line, *x50, until 0.99 s*. Tick the kinds to show, *Problems only* for the failures and faults, or type a word to filter. A click on a time shows it in the Timeline; a click on a line selects its skill or resource. The list follows the new lines; scroll up to read, come back to the bottom to follow again.

**Flowshop.** When a GRAFCET drives the scenario, a tab next to the Timeline says how fast the cell repeats its work and what slows it down. It measures the run shown each simulated second: the cycle time (the time between two parts), the parts per hour, and the critical circuit. The critical circuit is the loop of operations that sets the cycle time; only a faster operation on it shortens the cycle. **Event graph** draws one box per skill and the critical circuit in red. **Gantt** shows the work of each resource during three cycles, with the operations of the critical circuit in red. **Matrix** gives the processing times: a row per resource (robot, machine), a column per operation, and the work of each resource in one cycle. **Circuits** gives the time per part of each resource, and **Operations** the mean duration of each skill. The 3D view puts a red box around the robots and machines of the critical circuit. **Estimate the cycle** runs a copy of the scenario as fast as possible, until its end or its timeout, and measures it: the result is the one of `robotik-run --flowshop graph.json`, and the run shown does not change. **Check liveness** looks, without a run, for a situation where the GRAFCET blocks (a robot that waits for a machine that waits for the robot), as `robotik-run --check`: the **Liveness** tab shows what waits and how the cell gets there ([details](../reference/04-scenario-file.md#-check-that-the-grafcet-cannot-block)). **Export** writes the event graph for [TimedPetriNetEditor](https://github.com/Lecrapouille/TimedPetriNetEditor). Try it on the MachineTending demo (Demos > Machine tending > GRAFCET).

**Conversation.** When people talk to the robot (a scenario with a `dialog:` block), this tab is in front of the Execution graph. **Chat** shows each sentence as a bubble: the people on the left, the robots on the right, with the time and the words the robot asks for. Select words of a bubble with the mouse and press Ctrl+C to copy them; a right click on a bubble copies the sentence or the whole chat. While the language model thinks, the robot shows "..." and its skill `Reply` runs on the Timeline. The time goes on at x1, whatever the speed, because a real model thinks in wall time. Choose a person in the list, type a sentence and click **Say**: the microphones within range hear it as if this person said it. **What the robot believes** shows the text the model reads (the known objects, the facts, the plan). **Tools** shows the tools the model can call and their arguments. The **Model** list at the top of the tab chooses the language model of every dialog: the script of the scenario, or a model of `data/llms/` and `~/.config/robotik/llms/` (`local`: Qwen on your computer, Claude, OpenAI, Mistral). Try it on Demos > Pick and place > Dialog ([talking to the robot](../concepts/09-talking-to-the-robot.md)).

**Expand.** Every editor has a small icon in its top-right corner (four corners pointing out). Click it, or click the editor and press **Ctrl+Space**: the same window fills the work area while the run controls stay visible. This works for every editor, including Inspector, Files and plugin panels. The icon then points in: click it, or press **Ctrl+Space** again or **Esc**, to go back to the original positions and tab order. You can also right-click a window title for **Expand**, **Restore** or **Close**. Opening another editor from **Windows** restores the layout and focuses that editor. Exiting while expanded saves the original layout. A small live 3D view stays in the bottom-right corner while another editor is expanded. Its cross hides it; **3D scene** shows it again. Its restore icon returns to the layout.

The top buttons select a **layout preset**. **Ctrl+1** to **Ctrl+4** select the same presets. The first visit opens the default editors listed below, with the tab in **bold** in front. Then you can close or add editors from **Windows** and move them: leaving the preset keeps them, coming back shows them again where they were. The open editors of each preset are saved in `simulator.ini`; their positions are kept for the session. Editor identities and content state remain shared, so switching does not create copies. Clicking the active preset, or **Layout → Restore recommended layout**, reapplies its defaults.

| Preset | Default editors | Use it to |
|--------|-----------------|-----------|
| **Plugin** | Plugin, Files, Package details, Assets | Read the package, scenario, world, experiments and asset packs. Files shows YAML, PDDL, JSON and other files as text. Package details has no tabs of its own: it follows the tab read in Files (Scenario, World, Experiment). The Behavior tree and GRAFCET tabs show the file as text; their **Display** button draws it as a graph in Package details (live when it is the controller of the loaded scenario). A factory file (`.factory.yaml`) has a **Display** button too: Package details shows its flowshop table, a row per cell and per conveyor with the time a part stays on it, and the cycle time of the line. Planner opens its own editor. Right-click the folder name in Plugin to copy its path or read it again. |
| **Robot** | top: small 3D scene, beside it **Joints** and Teach Pendant; below, along the whole width: Joint plots (one line of controls: quantity (position to jerk, effort, errors to the reference), joints, time window, reference on or off, **Save CSV**) | The body: inspect joints and limits, move the robot by hand. |
| **Mission** | Execution graph as a list and Planner when used (tabs in the middle), **Conversation** in front of them when people talk to the robot; right: small 3D scene, then **Resources**, Assertions and plugin panels; below: **Timeline**, Events, **Flowshop** with a GRAFCET | The execution, and running skills by hand. Without a tree or a plan, the scene takes the middle and the list of skills sits on the right. |
| **Autonomy** | above: 3D scene and Cameras, the same size; below: World model and Perception side by side | Compare beliefs with the truth and with what the cameras see. |

The loaded plugin's panels open on first use and follow the same close, reopen, dock and expand rules as the other editors. They remain accessible in every preset, including Plugin. Their default position in ScenarioLogic is beside Resources; Robot places them beside Joints, Autonomy beside World model, and Plugin beside Files. Autonomy stays focused on sensing and beliefs; planning and execution belong to ScenarioLogic.

The **Cameras** editor shows every camera of the robot at once, in the grid that gives the largest pictures. A depth camera (`type: rgbd`) has a **Depth** box: it shows the distance the camera measures, near in white, far in dark grey, no measure in black. The camera of a robot never shows the helps of the operator: speech bubbles, names, axes, markers and the decorations of a plugin (the rays of the fly).

Main shortcuts (all of them in **Help → Keyboard shortcuts**, F1):

| Key | Does |
|-----|------|
| Space | Play / pause |
| `.` | One step, when paused |
| Ctrl+R / Ctrl+N | Replay with the same seed / the next seed |
| Ctrl+E | Emergency stop, or release it |
| Ctrl+Space | Expand the focused editor or restore the layout; Esc restores it too |
| F5 | Reload the scenario file (after you edit it) |

The 3D view moves like the camera of a strategy game: it looks at a point of the floor. The mouse acts only over the view; the keys too, and not while you type in a text field.

| Mouse or key | Does |
|--------------|------|
| Click | Select the robot or the object under the mouse (nothing: clear the selection). A selected object gets a light box where it is and an amber box where the robot believes it is |
| Left drag | Drag the floor: the point under the mouse stays under it |
| Right or middle drag | Turn around the point looked at, and up or down |
| Wheel, R / F | Zoom in / out |
| W A S D, arrows | Move along the floor |
| Q / E | Turn |
| Shift | Faster |

The camera glides to where you send it, at the same speed whatever the frame rate.

You can also give a scenario file directly:

```bash
./build/linux-gcc-debug/bin/robotik-sim build/linux-gcc-debug/lib/robotik/plugins/HelloWorld/scenarios/wave.scenario.yaml
```

`--screenshot view.png` plays the scenario, saves the 3D view into a PNG file and quits; `--at 6` takes it after 6 simulated seconds (3 by default, or at the end of the run if it ends before):

```bash
./build/linux-gcc-debug/bin/robotik-sim build/linux-gcc-debug/lib/robotik/plugins/DualArm/scenarios/conveyor.scenario.yaml --screenshot conveyor.png --at 6
```

`--screenshot-ui ui.png` does the same with the whole window, panels included (`--at 0`: without playing). `--workspace robot` restores the Robot preset and its default editors, and `--select skill:Grasp` (or `resource:gripper`, `robot:left`) chooses what the Inspector shows: handy to check the interface without a person in front of it. `--view timeline` opens and focuses the Timeline editor; `--maximize timeline` expands that editor (also `flowshop`).

Now try the reference demo, **Demos → Pick and place**: a 6-axis arm finds a red cube with its camera, takes it with a suction gripper and drops it in a box.

## 🤫 Run without a window: headless

The same scenario, in a terminal:

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/HelloWorld/scenarios/wave.scenario.yaml
```

`robotik-sim --headless` does the same run, with the same options and the same exit code: use it when only the simulator is installed.

Output:

```text
[PASS] controller.success  (controller.success = 1)
[PASS] (> wave.swing 0.4)  (wave.swing = 0.598172)
[PASS] (joint_limits_respected robot)  ((joint_limits_respected robot) = 1)
[PASS] default                  seed=1      controller succeeded at 6.01 s  time=6.01
wave: 1/1 runs passed
```

Read it like this:

- one line per **assertion**, with the **measured value** in parentheses;
- one summary line per **run**: the seed, why the run stopped (`controller succeeded at 6.01 s`) and the simulated time;
- the exit code: `0` all passed, `2` a run failed, `1` a file or a plugin could not load. This is what CI uses.

Options:

| Option | Effect |
|--------|--------|
| `--seed N` | Replaces the seed of the scenario (random layout, sensor noise, faults) |
| `--report file.json` | Writes a full JSON report: outcome, metrics, assertions, and the plans of the PDDL planner |
| `--trace` | Prints the history of the skills |
| `--only-failed report.json` | Plays again only the runs of an experiment that failed in this report, with the same seeds and inputs ([Play the failures again](../reference/08-experiment-file.md#-play-the-failures-again)) |
| `--keep-failures` | Adds the runs of an experiment that failed to its regressions file |
| `--jobs N` | Plays N runs of an experiment at the same time, each on a thread (0: one per core; 1, the default: one after the other). The report is the same, in the same order. With `--trace`, one run at a time |
| `--input name=value` | Gives a value to an input of the scenario ([Inputs](../reference/04-scenario-file.md#-inputs)); repeat it for each input |
| `--real-time [factor]` | Runs at the speed of the wall clock (times the factor, 1 by default) instead of as fast as possible: for a demo to watch, or a robot in the loop |

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/HelloWorld/scenarios/skills.scenario.yaml --trace
```

```text
  0 s  Home  SUCCEEDED  (0 s)
  0.01 s  Wave  SUCCEEDED  (4 s)
  4.02 s  Home  SUCCEEDED  (0.63 s)
[PASS] controller.success  (controller.success = 1)
...
```

## 💔 Break a test on purpose

The goal: see that a scenario *is* a test.

1. Open `build/linux-gcc-debug/lib/robotik/plugins/HelloWorld/scenarios/wave.scenario.yaml` in an editor (this is a copy made by `make`; the source is in `doc/tutorials/HelloWorld/scenarios/`). Do not create a new file there yet: a scenario must be listed in `plugin.yaml`, otherwise Headless says `scenario is not in a plugin package`.
2. Change the assertion `(> wave.swing 0.4)` into `(> wave.swing 0.9)`.
3. Run it again:

   ```bash
   ./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/HelloWorld/scenarios/wave.scenario.yaml; echo "exit code: $?"
   ```

   ```text
   [PASS] controller.success  (controller.success = 1)
   [FAIL] (> wave.swing 0.9)  (wave.swing = 0.598172)
   [PASS] (joint_limits_respected robot)  ((joint_limits_respected robot) = 1)
   [FAIL] default                  seed=1      controller succeeded at 6.01 s  time=6.01
            FAIL wave.swing > 0.9  (wave.swing = 0.598172, expected > 0.9, at 6.01 s)
   wave: 0/1 runs passed
   exit code: 2
   ```

   The failure keeps the **measured value**, the **expected bound** and the **time**: you know immediately the joint turned 0.6 rad, not 0.9.
4. Open the same file in the simulator. The assertion is red in the **Assertions** panel (Plugin workspace) and the status bar says `Assertions 2/3`, but the simulation **does not stop**: a failed assertion is a verdict, not an emergency stop.
5. Put back `0.4` (or run `make` again: it copies the sources over `build/`).

## 🧪 Run an experiment

An **experiment** runs several variants of a scenario, with several seeds, and compares them.

```bash
./build/linux-gcc-debug/bin/robotik-run \
    build/linux-gcc-debug/lib/robotik/plugins/PickAndPlace/experiments/pick_and_place.experiment.yaml \
    --report pick.json
```

```text
[PASS] nominal                  seed=11     controller succeeded at 7.4 s (perception truth)  time=7.4  ...
[PASS] wide_layout              seed=11     ...
[PASS] rigid                    seed=11     ...
[PASS] camera_down_at_start     seed=11     controller succeeded at 8.9 s (perception truth)  time=8.9  ...
pick_and_place_experiment: 12/12 runs passed
```

4 variants × 3 seeds = 12 runs. `pick.json` contains every run, every assertion, every metric. (`perception truth` means that the true cube position replaced the camera, as the scenario asks with `perception: { fidelity: truth }`: no image is rendered, with or without a window. See [Truth, description and belief](../concepts/02-worlds-scenarios-experiments.md#-truth-description-and-belief).)

## 🧰 The other programs

Some demos also have their own program, for uses the two hosts do not cover:

```bash
./build/linux-gcc-debug/bin/robotik-demo-line-follower --seed 4 --laps 1 --save map.png   # draws the path
./build/linux-gcc-debug/bin/robotik-demo-pick-and-place-rl --policy converged --envs 16 --threads 8 --episodes 32
./build/linux-gcc-debug/bin/robotik-demo-fly --brain reflex
./build/linux-gcc-debug/bin/robotik-demo-fly --headless --envs 8 --episodes 8 --seed 123456
```

All demos are described in [Case studies: the demos](../case-studies/README.md).

The files that you ran name each other: a plugin lists its scenarios, a scenario names its world. Every key is in the [reference](../reference/README.md#-the-files-of-a-plugin): [the scenario file](../reference/04-scenario-file.md) and [the experiment file](../reference/08-experiment-file.md) first.

Next: [Four small programs, one per layer](02-four-small-programs.md).
