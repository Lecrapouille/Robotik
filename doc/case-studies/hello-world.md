# 👋 HelloWorld

[⏫ Case studies](README.md)

A 6-axis arm stands alone on a floor. It has nothing to pick and nobody to serve: it waves, it reaches a point three centimetres in front of its tool, and it runs one skill from a behavior tree. HelloWorld is the plugin of the tutorials. Each scenario is one lesson, and each lesson adds one idea to the one before. It is also a fixture of the tests: the plugin unit tests load it (`tests/Plugin/TestPlugin.cpp`).

![The HelloWorld arm during the skills scenario, at 1.5 s: the skill Wave swings the base joint.](images/hello-world.png)

## ▶ Watch it

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/HelloWorld/scenarios/reach.scenario.yaml
./build/linux-gcc-debug/bin/robotik-sim build/linux-gcc-debug/lib/robotik/plugins/HelloWorld/scenarios/skills.scenario.yaml
```

In the simulator, the plugin adds a panel, a menu entry and a key binding: **H** sends the arm home.

## 🔍 One lesson per scenario

| Scenario | The lesson | Tutorial |
|----------|------------|----------|
| `hello` | The smallest scenario logic: one metric and an end | [Your first plugin](../tutorials/04-your-first-plugin.md) |
| `wave` | Joint commands, forward kinematics | [Move the arm](../tutorials/05-move-the-arm.md) |
| `reach` | Inverse kinematics, an assertion that is red at the start and turns green (`within:`) | [Move the arm](../tutorials/05-move-the-arm.md) |
| `skills` | A skill (`Wave`) ordered by a behavior tree | [A skill and a behavior tree](../tutorials/06-skills-and-a-behavior-tree.md) |
| `hello_experiment` | The same scenarios with other values and seeds | [Getting started](../tutorials/01-getting-started.md#-run-an-experiment) |

## 🧪 Try this

`reach` gives the arm 5 s to put its tool within 2 cm of the target. The arm needs 0.27 s. Give it 0.1 s instead, on the copy in `build/` (`within: 0.1` in `scenarios/reach.scenario.yaml`), and run it again:

```text
[PASS] controller.success  (controller.success = 1)
[FAIL] (< reach.error 0.02)  (reach.error = 0.0258738, not true within 0.100000 s)
[FAIL] default                  seed=1      controller succeeded at 0.27 s  time=0.27
         FAIL (< reach.error 0.02)  (reach.error = 0.0258738, not true within 0.100000 s, expected < 0.02, at 0.1 s)
reach: 0/1 runs passed
```

The controller succeeded, but the run failed: the arm was still 2.6 cm away at 0.1 s. A verdict is the set of assertions, not the end of the controller. Copy the source file again over the copy when you are done.

## 📁 Files

`doc/tutorials/HelloWorld/`: `worlds/arm.world.yaml` (the arm), `scenarios/` (one file per lesson, and the trees `skills.bt.yaml` and `skills_retry.bt.yaml`), `experiments/hello.experiment.yaml`, `src/` (`HelloLogic`, `WaveLogic`, `ReachLogic`, the skill `WaveSkill`, `Plugin.cpp`).

## 🔗 See also

- [Your own plugin](../tutorials/07-your-own-plugin.md): the tutorial that writes a plugin like this one from zero.
- [Plugins](../reference/01-plugin.md): the plugin class and `plugin.yaml`.
