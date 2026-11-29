# 🛎 Reception

People walk, queue and talk in the hall of a reception robot, as the story of the scenario says ([The story of a scenario](../../doc/reference/story-file.md)). The robot, a LimX HU_D04 humanoid of the plugin HumanoidWalk, stands behind the desk. It turns its head to the person it attends to, greets who comes, registers the woman and shows the way to the man. [ROADMAP-HRI.md](../../ROADMAP-HRI.md) lists what it still needs.

## 🧠 The robot

The tree [scenarios/reception.bt.yaml](scenarios/reception.bt.yaml) runs two things at once: the eyes (the skill `LookAt`) and the voice, a list of reactive behaviors (greet, register, show the way) in the manner of the schedules of Half-Life ([Reactive behaviors](../../doc/concepts/04-skills-and-behavior-trees.md#-reactive-behaviors)). The sentences are in the `parameters` of the scenario: one skill `Say(id)` each.

The robot sees the people with the camera of its head: YOLOX finds them, the tracker follows them, YuNet and SFace tell who they are ([Perceiving people](../../doc/concepts/09-perceiving-people.md)). `make robotik_reception` downloads the three networks into `data/models/` and checks their SHA256. Headless there is no image: the scenario asks for the true positions of the people instead (`perception: { blind: truth }`). The metric `reception.gaze_error` is the angle between where the head looks and the person attended to.

## ▶ Run

```bash
make robotik_reception
./build/linux-gcc-debug/bin/RobotIK-Headless build/linux-gcc-debug/lib/robotik/plugins/Reception/scenarios/welcome.scenario.yaml --trace
./build/linux-gcc-debug/bin/RobotIK-Simulator build/linux-gcc-debug/lib/robotik/plugins/Reception/scenarios/welcome.scenario.yaml   # Space: play
```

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
- The robot does not move its body: it cannot guide a visitor yet.
