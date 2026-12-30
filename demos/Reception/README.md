# 🛎 Reception

People walk, queue and talk in the hall of a reception robot, as the story of the scenario says ([The story of a scenario](../../doc/reference/07-story-file.md)). In `welcome`, the LimX HU_D04 humanoid of the plugin HumanoidWalk stands behind the desk. It turns its head to the person it attends to, greets who comes, checks the woman's appointment, records her arrival and shows the way to the man. See [how the robot perceives people](../../doc/concepts/10-perceiving-people.md).

See [shared camera preprocessing and YOLOX](../../extensions/onnx/README.md) for the pixel coordinates and confidence scores.

## 🏢 The hall

All scenarios share the [hall](worlds/hall.world.yaml). The carpet leads from the entrance to the desk. The waiting area sits beside the path to meeting room A. The open side lets you see the visitors from above.

The camera sees the furniture and walls. They are static props without physical contacts. If you move them, check the [places in the story](scenarios/hall.story.yaml) and the [escort route](scenarios/escort.scenario.yaml).

## 🧠 The robot

The tree [scenarios/reception.bt.yaml](scenarios/reception.bt.yaml) runs two things at once: the eyes (the skill `LookAt`) and the voice, a list of reactive behaviors (greet, register, show the way) in the manner of the schedules of Half-Life ([Reactive behaviors](../../doc/concepts/07-skills-and-behavior-trees.md#-reactive-behaviors)). The greeting and directions are in the scenario parameters: one skill `Say(id)` each. The skill `CheckIn` checks the agenda and speaks its result.

The robot sees the people with the camera of its head: YOLOX finds them, the tracker follows them, YuNet and SFace tell who they are ([Perceiving people](../../doc/concepts/10-perceiving-people.md)). `make robotik_reception` downloads YuNet and SFace into `data/models/` and checks their SHA256. YOLOX and the camera come with the humanoid, from the pack `robotik.limx` of HumanoidWalk (`use: robotik.limx.hu_d04_01_head_camera`), which downloads the network. By default, `welcome` reads the positions of the actors directly (`truth`). The head can follow a visitor even when the camera produces no image. The metric `reception.gaze_error` is the angle between where the head looks and the person attended to.

## ▶ Run

```bash
make robotik_reception
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/Reception/scenarios/welcome.scenario.yaml --trace
./build/linux-gcc-debug/bin/robotik-sim build/linux-gcc-debug/lib/robotik/plugins/Reception/scenarios/welcome.scenario.yaml   # Space: play
```

## 📷 See what the robot detects

In Reception, select **Detect visitors with the head camera (YOLOX)**. Press Space and open the Cameras panel. Green boxes mark the people in the image. The Perception panel lists the detections. You can also start with the camera panel open.

```bash
./build/linux-gcc-debug/bin/robotik-sim build/linux-gcc-debug/lib/robotik/plugins/Reception/scenarios/camera.scenario.yaml --maximize camera
```

The [camera scenario](scenarios/camera.scenario.yaml) uses `sensed`. It checks that YOLOX detects at least one person and that the robot greets a visitor. The metric `reception.person_detections` counts the people detected in the latest frame. It can be zero between two calls to YOLOX.

To run the full visit with the camera, let the simulator draw the images offscreen. [`robotik-run` cannot draw them](../../doc/concepts/12-simulated-and-real-sensors.md).

```bash
./build/linux-gcc-debug/bin/robotik-sim --headless build/linux-gcc-debug/lib/robotik/plugins/Reception/scenarios/welcome.scenario.yaml --input vision=sensed --trace
```

## 📁 The agenda and arrivals

The scenario parameters contain the local agenda under `reception.appointments`. Each appointment has an `id`, a `visitor`, a `host`, a `time` and a `room`. The time is an hour such as `"10:00"`; the check-in compares it with the hour of the clock of the mission.

The visitor's sentences tell their meaning beside their words: the slots `name`, `host` and `time` (`tells:` of a `say`). The scenarios use `hearing: { fidelity: meaning }`, so the microphone gives these slots to the robot: a mock of the understanding, written in the report. A language model that finds the slots in the words can replace this mock later; the check-in does not change. The declared name does not depend on the name of the visual track.

`CheckIn` reads the slots of every sentence of the person it attends to. While a slot is missing, it asks for it (`ask_name`, `ask_host`, `ask_time`, with `asks:`) and waits 10 s for the answer; no answer ends with `request_not_understood`. It records an arrival only when all three fields match one appointment. It confirms the host, time and room from that appointment. A missing appointment or several matching appointments produce a refusal without an arrival. A repeated request for the same appointment keeps the first arrival. The register stores the arrival time from the mission clock and clears arrivals when the simulation resets.

The metric `reception.registered` counts arrivals in this register. The story cannot change the register. A visitor who asks for directions does not increase this count. The robot does not notify the host or create a new appointment yet.

The `welcome` scenario checks one arrival and the order of the queue.

## 🎲 One check-in, many runs

What the visitor says changes from one run to the next. The [check_in scenario](scenarios/check_in.scenario.yaml) writes the visitor once and declares five inputs: when she comes (`arrival`, from 20 min early to 30 min late), what she says first (`all`, `name`, `nothing`), whom she comes to see (`Martin`, in the agenda, or `Durand`, not in it), whether she answers the questions, and what the microphone gives (`meaning` or `text`). The assertions say what must happen in each case, with `when:`.

The run starts at the hour she comes: `clock: { time_of_day: "10:00", offset: "${input.arrival}" }`. `CheckIn` compares the hour of the clock (`RobotContext::time_of_day`) with the time of the meeting. A visitor more than 15 min late (`reception.late_after`, in seconds) hears `too_late` and is not registered; a visitor more than 5 min early is registered and hears that the host expects her later.

The visitor is written in [scenarios/visitor.story.yaml](scenarios/visitor.story.yaml): `introduce_all`, `introduce_name`, `introduce_nothing`, and `answer`. Her words come from what the actor knows (`story.actors.woman.knows`: name, host, time, and the sentences that say them). One event per slot answers the question of the robot (`for_each: { slot: [name, host, time] }`).

Run the first value of each input, or other values:

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/Reception/scenarios/check_in.scenario.yaml --trace
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/Reception/scenarios/check_in.scenario.yaml --input says_first=nothing --input host=Durand --trace
```

The [reception experiment](experiments/reception.experiment.yaml) plays the family: 18 pairwise runs of the 120 combinations, 3 runs where the agenda has no match, the 6 arrivals of a visitor the robot understands, and the 3 escorts, in about 20 s. Its report gives the coverage of each input value, and the assertions that no run judged:

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/Reception/experiments/reception.experiment.yaml
```

## ▶ Accompany a visitor

The [escort scenario](scenarios/escort.scenario.yaml) adds accompaniment after a successful arrival registration. The robot announces the departure, follows a route around the desk, then returns to reception. Success requires both the robot and its visitor near the meeting room. The attention stays on the registered visitor during accompaniment.

The [plugin](src/Plugin.cpp) gives the guide and the return skill the same
drive and reserves it for one skill at a time. [EscortSkill](src/Escort.cpp)
captures one visitor at departure. It stops on a stale track or when the
visitor falls behind. Two distance thresholds prevent rapid restarts.
At the final waypoint it waits for the visitor to reach the room.

The [platform](src/PlanarBase.cpp) models an ideal translation in world
coordinates. For a constant command over one step it applies
$\mathbf{p}_{k+1}=\mathbf{p}_k+\mathbf{v}_k\Delta t$.
The backend updates simulated truth. Only the estimated pose and the
visitor track inform the guide. This isolates the escort protocol from
navigation and locomotion.
The humanoid keeps its posture while its base translates. The backend reports the base pose through the runtime, and the skill reads estimated localization and person beliefs. `reception.navigation_mock = 1` identifies this mode in the report. It does not test the walking policy, balance or contacts.

```bash
make robotik_reception
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/Reception/scenarios/escort.scenario.yaml --trace
```

`parameters.escort.routes` maps each room name from the agenda to a path in world coordinates. Each point is `[x, y, z]`; navigation uses X and Y and keeps the platform height. `return_path` takes the platform back to the desk. These routes are configured manually. The platform does not find paths or avoid moving obstacles.

The platform stops when the visitor is more than `stop_distance` away. It resumes when the visitor is within `resume_distance`. These two distances prevent repeated starts and stops at one threshold. An observation older than `fresh_for` also stops the platform. After `lost_timeout` without a fresh observation, the skill fails and the tree returns the robot to reception. The failure does not announce arrival at the meeting room.

The input `trouble` chooses what the visitor does on the way: `none`, `pause` (she stops for seven seconds, then follows again) or `lost` (she leaves the world during accompaniment). All three runs check the return to the desk and that the platform stops while it waits:

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/Reception/scenarios/escort.scenario.yaml --input trouble=lost --trace
```

`reception.guide_wait_time` measures the time spent waiting.

## 🧪 Predict the next command

Open [EscortSkill::checkVisitor](src/Escort.cpp) and the
[escort parameters](scenarios/escort.scenario.yaml). Assume the same visitor
is visible, the observation is fresh and the next waypoint is still ahead.

| Gap in metres | Previous state | May the guide move? |
|---:|---|---|
| 2.0 | Moving | Yes |
| 2.3 | Moving | No, the gap exceeds 2.2 m |
| 2.0 | Waiting | No, the visitor has yet to reach 1.7 m |
| 1.7 | Waiting | Yes |

At 2.0 m the answer depends on the previous state. This is hysteresis.
[The C++ test](../../tests/Plugin/TestEscort.cpp) checks the speed command.
Now compare what happens to the whole visit.

```bash
build=build/linux-gcc-debug
scenario="$build/lib/robotik/plugins/Reception/scenarios/escort.scenario.yaml"
"$build/bin/robotik-run" "$scenario" --input trouble=pause --trace
"$build/bin/robotik-run" "$scenario" --input trouble=lost --trace
```

Why can a seven-second pause succeed with a four-second loss timeout?
A stationary visitor can still be seen. Only missing or stale observations
start the loss timer. In the second run, the scenario expects `Guide` to
fail and `ReturnToDesk` to succeed. Check the [tree](scenarios/escort.bt.yaml)
to see which branch handles that failure.

[Back to the demo guide](../README.md)

## 🧍 The people

The woman, the man and the child are made with [MakeHuman](https://static.makehumancommunity.org) in Blender, by the add-on MPFB. Their bodies, skins, hair and clothes come from the asset packs of MakeHuman, under CC0. The files are not in git. Without them, the build copies `Soldier.glb` in their place.

To make them, install Blender and MPFB (Edit > Preferences > Get Extensions, search MPFB), then run:

```bash
make reception-people
```

The first run downloads three asset packs of MakeHuman into `~/.cache/robotik/mpfb-packs`: the system assets (280 MB), the face units and the visemes (0.5 MB). It installs them in MPFB. It then writes `data/people/woman.glb`, `man.glb` and `child.glb`, in about 10 seconds each.

[people/people.json](people/people.json) describes each person: the sliders of MakeHuman (gender, age, height, weight, origin), the skin, the eyes, the eyebrows, the hair and the clothes, by the name of their folder in the packs. Each GLB has:

- the Mixamo skeleton of MPFB (52 joints);
- the 52 face units of ARKit (`eyeBlinkLeft`, `mouthSmileLeft`...) and the visemes as morph targets, for the expressions of a face;
- the clips idle, walk and run of `Xbot.glb` (three.js), named Idle, Walk and Run, moved onto the new body by [people/make_people.py](people/make_people.py). Each bone turns in the world as its Mixamo bone does, from a rest where it points the same way: toward the head of the next bone of its chain, because a glTF file has no bone ends (Blender makes them all point up for `Xbot.glb`). The clips of `Soldier.glb` are those of a soldier on guard: shoulders forward, legs apart.

## 🚧 Limits

- The clips come from a Mixamo character, so their license is not checked.
- The renderer does not show the morph targets yet: the faces keep the neutral expression.
- The detectors are trained on photos; no run in the simulator has checked them on the rendered people yet.
- The robot gets the meaning of the words from the story (`hearing: meaning`); with `text`, it understands nothing yet. Arrivals stay in memory for one run; no external calendar is connected.
- Accompaniment uses a kinematic mock with manually configured paths. Humanoid walking and obstacle avoidance remain to be connected.
