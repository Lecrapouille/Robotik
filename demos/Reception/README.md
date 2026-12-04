# 🛎 Reception

People walk, queue and talk in the hall of a reception robot, as the story of the scenario says ([The story of a scenario](../../doc/reference/story-file.md)). In `welcome`, the LimX HU_D04 humanoid of the plugin HumanoidWalk stands behind the desk. It turns its head to the person it attends to, greets who comes, checks the woman's appointment, records her arrival and shows the way to the man. [ROADMAP-HRI.md](../../ROADMAP-HRI.md) lists what it still needs.

## 🧠 The robot

The tree [scenarios/reception.bt.yaml](scenarios/reception.bt.yaml) runs two things at once: the eyes (the skill `LookAt`) and the voice, a list of reactive behaviors (greet, register, show the way) in the manner of the schedules of Half-Life ([Reactive behaviors](../../doc/concepts/04-skills-and-behavior-trees.md#-reactive-behaviors)). The greeting and directions are in the scenario parameters: one skill `Say(id)` each. The skill `CheckIn` checks the agenda and speaks its result.

The robot sees the people with the camera of its head: YOLOX finds them, the tracker follows them, YuNet and SFace tell who they are ([Perceiving people](../../doc/concepts/09-perceiving-people.md)). `make robotik_reception` downloads the three networks into `data/models/` and checks their SHA256. Headless there is no image: the scenario asks for the true positions of the people instead (`perception: { blind: truth }`). The metric `reception.gaze_error` is the angle between where the head looks and the person attended to.

## ▶ Run

```bash
make robotik_reception
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/Reception/scenarios/welcome.scenario.yaml --trace
./build/linux-gcc-debug/bin/robotik-sim build/linux-gcc-debug/lib/robotik/plugins/Reception/scenarios/welcome.scenario.yaml   # Space: play
```

## 📁 The agenda and arrivals

The scenario parameters contain the local agenda under `reception.appointments`.
Each appointment has an `id`, a `visitor`, a `host`, a `time` and a `room`.
The time is a label such as `"10:00"`; it does not use the simulation clock.

The visitor's sentences tell their meaning beside their words: the slots `name`, `host` and `time` (`tells:` of a `say`).
The scenarios use `hearing: { fidelity: meaning }`, so the microphone gives these slots to the robot: a mock of the understanding, written in the report.
A language model that finds the slots in the words can replace this mock later; the check-in does not change.
The declared name does not depend on the name of the visual track.

`CheckIn` reads the slots of every sentence of the person it attends to.
While a slot is missing, it asks for it (`ask_name`, `ask_host`, `ask_time`, with `asks:`) and waits 10 s for the answer; no answer ends with `request_not_understood`.
It records an arrival only when all three fields match one appointment.
It confirms the host, time and room from that appointment.
A missing appointment or several matching appointments produce a refusal without an arrival.
A repeated request for the same appointment keeps the first arrival.
The register stores the arrival time from the mission clock and clears arrivals when the simulation resets.

The metric `reception.registered` counts arrivals in this register.
The story cannot change the register. A visitor who asks for directions does not increase this count.
The robot does not notify the host or create a new appointment yet.

The `welcome` scenario checks one arrival and the order of the queue.
The refusal scenario checks the questions and an empty agenda: the visitor forgets the time, the robot asks for it, then finds no appointment and records no arrival:

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/Reception/scenarios/check_in_refused.scenario.yaml --trace
```

## ▶ Accompany a visitor

The [escort scenario](scenarios/escort.scenario.yaml) adds accompaniment after a successful arrival registration.
The robot announces the departure, follows a route around the desk, then returns to reception.
Success requires both the robot and its visitor near the meeting room.
The attention stays on the registered visitor during accompaniment.

This stage uses a kinematic mobile platform mock. The humanoid keeps its posture while its base translates.
The backend reports the base pose through the runtime, and the skill reads estimated localization and person beliefs.
`reception.navigation_mock = 1` identifies this mode in the report.
It does not test the walking policy, balance or contacts.

```bash
make robotik_reception
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/Reception/scenarios/escort.scenario.yaml --trace
```

`parameters.escort.routes` maps each room name from the agenda to a path in world coordinates.
Each point is `[x, y, z]`; navigation uses X and Y and keeps the platform height.
`return_path` takes the platform back to the desk.
These routes are configured manually. The platform does not find paths or avoid moving obstacles.

The platform stops when the visitor is more than `stop_distance` away.
It resumes when the visitor is within `resume_distance`.
These two distances prevent repeated starts and stops at one threshold.
An observation older than `fresh_for` also stops the platform.
After `lost_timeout` without a fresh observation, the skill fails and the tree returns the robot to reception.
The failure does not announce arrival at the meeting room.

The [pause scenario](scenarios/escort_pause.scenario.yaml) stops the visitor for seven seconds, then lets her follow again.
The [lost visitor scenario](scenarios/escort_lost.scenario.yaml) hides her during accompaniment.
All three scenarios check the return to the desk and that the platform stops while it waits.
`reception.guide_wait_time` measures the time spent waiting.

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
- Dialogue uses exact scripted transcripts. Arrivals stay in memory for one run; no external calendar is connected.
- Accompaniment uses a kinematic mock with manually configured paths. Humanoid walking and obstacle avoidance remain to be connected.
