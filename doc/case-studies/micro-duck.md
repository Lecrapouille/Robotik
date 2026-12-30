# 🦆 Micro Duck

[⏫ Case studies](README.md)

A small walking robot of 25 cm, the Pollen Robotics Microduck, explores a room. On its way lies a light toy box. The duck walks into it, pushes it out of the way, turns left along the sofa, turns left again and comes back. It walks with the official `velstand` policy of Pollen (ONNX), as the humanoid of [Humanoid walk](humanoid-walk.md) does, but here the world pushes back: the walls and the furniture are one fixed body of MuJoCo, and the box is a free body that slides when the duck hits it. No training is needed.

![The Micro Duck in its room at 6 s, after it pushed the yellow toy box.](images/micro-duck.png)

## ▶ Watch it

```bash
make robotik_microduck  # fetches its repositories and ONNX Runtime, prepares its data once
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/MicroDuck/scenarios/tour.scenario.yaml --trace
```

```text
  0 s  Stand  SUCCEEDED  (0.015 s)
  0.02 s  Forward  SUCCEEDED  (5 s)
  5.025 s  TurnLeft  SUCCEEDED  (2 s)
  7.03 s  Forward  SUCCEEDED  (5 s)
  12.035 s  TurnLeft  SUCCEEDED  (2 s)
  14.04 s  Forward  SUCCEEDED  (5 s)
[PASS] controller.success  (controller.success = 1)
[PASS] (> duck.height_min 0.09)  (duck.height_min = 0.112537)
[PASS] (> (pose_error toy) 0.15)  ((pose_error toy) = 0.330871)
[PASS] (> duck.distance 2.0)  (duck.distance = 3.10567)
[PASS] default                  seed=1      controller succeeded at 19.05 s (physics abstract, toy: rigid)  time=19.05
tour: 1/1 runs passed
```

The duck pushed the box 33 cm away, walked 3.1 m and never fell (its trunk stayed above 9 cm).

| Scenario | What happens |
|----------|--------------|
| `walk_forward` | Walk straight for 8 s on an empty floor (a test) |
| `tour` | Push the toy box, turn left, walk, turn left, walk back (a behavior tree) |
| `drive` | (simulator) the **Micro Duck** panel gives the command (forward, left, turn, Stop) |
| `pollen_walk_forward`, `pollen_drive` | The same robot driven by the official simulator of Pollen ([Install the Pollen MicroDuck simulator](../guides/install-microduck-simulator.md)) |

## 🔍 How it works

- **The physics of the core.** The scenario logic does not build its own physics. In `setup` it tunes `SimulatedCell::physicsOptions()` (a floating base, no gravity compensation, the step of the policy, the exact rotor inertia of the small servos), and the core builds the physics with the room and the box of the world.
- **Real contacts, where they matter.** The box is a prop made rigid by the scenario (`physics.overrides: { toy: rigid }`): `(pose_error toy)` measures how far the duck pushed it. The rest of the scenario stays at the `abstract` level.
- **Slower than asked.** With simple joint servos instead of the motor model used in the training, a command of 0.4 m/s gives about 0.14 m/s. `duck.displacement` measures the real progress; `duck.distance` also counts the sway of the trunk.

## 🧪 Try this

Make the box a ghost: set `toy: abstract` in `physics.overrides` (on the copy of `tour.scenario.yaml` in `build/`):

```text
[FAIL] (> (pose_error toy) 0.15)  ((pose_error toy) = 0)
[PASS] (> duck.distance 2.0)  (duck.distance = 3.21471)
[FAIL] default                  seed=1      controller succeeded at 19.05 s (physics abstract, toy: abstract)  time=19.05
```

At the `abstract` level, a prop is not a body of the physics: the duck walks through the box, and the box does not move at all. The duck even walks a little further. The assertion on `(pose_error toy)` is the only one that sees it: without it, this run would pass. The report line gives the level of each entity, so a reader knows which contacts were real.

## 🔗 See also

- [demos/MicroDuck/README.md](../../demos/MicroDuck/README.md): the policy, the room, the official simulator of Pollen.
- [Another simulator](../reference/10-external-simulator.md): the same duck driven by another physics engine.
- [The scenario file: physics fidelity](../reference/04-scenario-file.md#-physics-fidelity).
