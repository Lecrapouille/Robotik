# 🎨 Painter

[⏫ Case studies](README.md)

An arm paints a picture in four colours. It dips its brush in a pot, paints one stroke on a canvas, rinses the brush in a bucket of water, and goes on with the next colour. The canvas stands on an easel, and the easel stands on the floor with nothing to hold it: push it, and it slides or falls. A painter that knocks its easel over has failed, even if every stroke is on the canvas. So the scenario asks two questions: are the strokes straight, and did the easel stay where it was?

![The arm paints on the canvas of the easel, at 6 s; the paint pots and the water bucket are at its foot.](images/painter.png)

## ▶ Watch it

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/Painter/scenarios/painter.scenario.yaml --trace
```

```text
[PASS] (< painter.stroke_deviation 0.003)  (painter.stroke_deviation = 0.00195186)
[PASS] controller.success  (controller.success = 1)
[PASS] (tool_is_attached brush robot.flange)  ((tool_is_attached brush robot.flange) = 1)
[PASS] (joint_limits_respected robot)  ((joint_limits_respected robot) = 1)
[PASS] (== (collision_count robot) 0)  ((collision_count robot) = 0)
[PASS] (< (pose_error easel) 0.002)  ((pose_error easel) = 2.81978e-05)
[PASS] (< (pose_error canvas) 0.005)  ((pose_error canvas) = 0.00146782)
[PASS] (on canvas easel)  ((on canvas easel) = 1)
[PASS] brush loaded before the first stroke  (2/2 reached)
[PASS] default                  seed=7      controller succeeded at 111.53 s  time=111.53
painter: 1/1 runs passed
```

The easel moved 0.03 mm in 111 s of painting, and the strokes are never more than 2 mm from a straight line.

## 🔍 How it works

**A world that can fall.** The easel is a free body of MuJoCo, and the canvas is a free box that rests on it. Both are entities of `worlds/painting_lab.world.yaml`; the scenario logic finds them by their id and only gives the gestures. "Zero collision" does not prove that the easel stayed in place, so the scenario measures it:

```yaml
  - { condition: (< (pose_error easel) 0.002), phase: always }
  - { condition: (< (pose_error canvas) 0.005), phase: always }
  - { condition: (on canvas easel), phase: end }
  - name: brush loaded before the first stroke
    sequence: [ (skill_succeeded dip), (skill_started mark) ]
```

**Strokes from files.** Each stroke is a [trajectory](../concepts/05-waypoints-and-trajectories.md) in `scenarios/trajectories/`, written in the frame of the easel. Move the easel in the world, and the strokes move with it.

**Straight strokes.** Between two targets far apart, each joint moves on its own, and the brush draws an arc (2 to 3 cm off the line). Stiff joints alone do not fix it. So `Mark` cuts each stroke into steps of 2 mm, each one a target of the inverse kinematics, and the joints of the arm are stiff (`kp` 1500, `kd` 80). The plugin publishes `painter.stroke_deviation`, the largest distance between the inked points and the straight line, and the scenario asserts it. The values are in `parameters:` of the scenario:

```yaml
  parameters:
    stroke_step: 0.002
    stroke_tolerance: 0.02
    arm_gains: { kp: 1500, kd: 80 }
```

**Colours from the tree.** Custom tree nodes (`Dip`, `Mark`, `Rinse`) give the colour to the skills ([Give arguments to a skill from the tree](../guides/write-tree-nodes.md)).

**With the PDDL planner** (`scenarios/painter_pddl.scenario.yaml`): the goal is the four layers painted and a clean brush. The facts `(before red black)`… give the order of the layers, and the planner finds the twelve gestures (dip, mark, rinse per colour). The robot cannot see the paint: the observers read what the gestures did (`Stroke::brush`, `Stroke::painted` in `src/PainterScene.hpp`).

## 🧪 Try this

**Paint faster, paint worse.** Set `stroke_step: 0.05` (5 cm steps) on the copy in `build/`. The arm finishes 19 s earlier, and the strokes bend:

```text
[FAIL] (< painter.stroke_deviation 0.003)  (painter.stroke_deviation = 0.00562451)
[FAIL] default                  seed=7      controller succeeded at 92.87 s  time=92.87
```

**A slippery floor, a heavy canvas.** The experiment paints again on a floor with a friction of 0.1, and with a canvas four times heavier (2 kg):

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/Painter/experiments/painter.experiment.yaml
```

```text
[PASS] nominal                  seed=7      controller succeeded at 111.53 s  time=111.53  (pose_error easel)=2.81978e-05  (pose_error canvas)=0.00146782  (collision_count robot)=0  painter.stroke_deviation=0.00195186  painter.inked=703
[PASS] slippery_floor           seed=7      controller succeeded at 111.53 s  time=111.53  (pose_error easel)=2.71784e-07  (pose_error canvas)=0.00143768  (collision_count robot)=0  painter.stroke_deviation=0.00195189  painter.inked=703
[PASS] heavy_canvas             seed=7      controller succeeded at 111.53 s  time=111.53  (pose_error easel)=3.1851e-05  (pose_error canvas)=0.00147622  (collision_count robot)=0  painter.stroke_deviation=0.00195186  painter.inked=703
...
painter_experiment: 6/6 runs passed
```

The six runs pass: the brush never pushes the easel hard enough to slide it, even on ice. The easel even moves less on the slippery floor (0.0003 mm) than on the normal one (0.03 mm), and the metrics do not say why. A result that you did not expect is worth a second look: it is often where the next question of a scenario comes from.

## 📁 Files

`demos/Painter/`: `worlds/painting_lab.world.yaml` (the arm, the brush, the pots, the bucket, the easel and the canvas), `scenarios/painter.scenario.yaml`, `painter.bt.yaml`, `painter_pddl.scenario.yaml`, `painter.domain.pddl`, `scenarios/trajectories/`, `experiments/painter.experiment.yaml`, `data/` (the easel), `src/` (the skills, the tree nodes, `PainterScene`).

## 🔗 See also

- [Waypoints and trajectories](../concepts/05-waypoints-and-trajectories.md): the strokes as files.
- [Joint and linear moves](../concepts/06-joint-and-linear-moves.md): why a joint move draws an arc.
- [The scenario file: physics fidelity](../reference/04-scenario-file.md#-physics-fidelity): free bodies.
