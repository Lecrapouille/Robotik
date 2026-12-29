# 🚶 Humanoid walk

[⏫ Case studies](README.md)

A humanoid of 31 joints, the LimX HU_D04_01, stands up and walks in a circle of one metre. Nobody wrote how it walks: LimX trained a neural network (a policy) in their own simulator, and RobotIK runs it as it is, from an ONNX file. The robot and the policy come from the LimX repositories (Apache-2.0), and ONNX Runtime runs the policy. The question of this demo is not "can RobotIK train a walk?" but "can a walk trained elsewhere be one more skill of a mission, next to the others?".

![The humanoid walks on its circle, at 8 s.](images/humanoid-walk.png)

## ▶ Watch it

```bash
make robotik_humanoid_walk  # fetches its repositories and ONNX Runtime, prepares its data once
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/HumanoidWalk/scenarios/walk_circle.scenario.yaml --trace
```

```text
  0 s  Stand  SUCCEEDED  (0.999 s)
  1 s  Walk  SUCCEEDED  (24.999 s)
[PASS] controller.success  (controller.success = 1)
[PASS] (> humanoid.height_min 0.7)  (humanoid.height_min = 0.882378)
[PASS] (> humanoid.turns 1)  (humanoid.turns = 1.30405)
[PASS] (> humanoid.radius 0.6)  (humanoid.radius = 0.918705)
[PASS] (< humanoid.radius 1.4)  (humanoid.radius = 0.918705)
```

The trunk never went lower than 0.88 m (the robot did not fall), the robot turned 1.3 times, and the radius of its circle is 0.92 m for 1 m asked.

In the simulator, the **Humanoid** panel changes the command while the robot walks: forward, left, turn and Stop. To walk until you stop the run, set `walk_duration: 0` and remove the `timeout` line in a copy of the scenario, then open the copy in the simulator. The plugin has a second scenario, `serve_coffee`: the same walk serves two cups under a PDDL plan ([Humanoid serves coffee](humanoid-coffee.md)).

## 🔍 How it works

- The tree is two skills, `Stand` then `Walk` (`walk_circle.bt.yaml`). The policy is inside `Walk`: for the tree, a learned walk is a skill like the others.
- `WalkScenario` plugs a MuJoCo backend with a **floating base** (the trunk is free in space, as for any robot that walks), without gravity compensation, with the joint gains of the policy on each joint.
- The plugin owns the clock (`clock: plugin` in `plugin.yaml`): it steps the physics every 1 ms, and `Walk` runs the policy every 10 steps (100 Hz) on the **IMU and the joint encoders only**, as on the real robot. The truth only feeds the metrics (`humanoid.height_min`, `humanoid.turns`, `humanoid.radius`).
- When the IMU is lost or the robot lies down, `Walk` fails and puts the joints in damping mode, as the real robot does: it falls, with its joints damped.

## 🧪 Try this

Cut the IMU in the middle of the walk. Add a fault to the copy of `walk_circle.scenario.yaml` in `build/`:

```yaml
  faults:
    - { at: 10.0, resource: imu, action: disable }
```

```text
  0 s  Stand  SUCCEEDED  (0.999 s)
  1 s  Walk  FAILED (failed: no_imu_reading)  the IMU gives no valid reading  (9.002 s)
[FAIL] controller.success  (controller.success = 0)
[PASS] (> humanoid.height_min 0.7)  (humanoid.height_min = 0.882378)
[FAIL] (> humanoid.turns 1)  (humanoid.turns = 0.467885)
[FAIL] default                  seed=1      controller failed at 10.01 s  time=10.01
```

`Walk` stops at once with a reason that a tree can read (`no_imu_reading`): a policy without its sensor must not guess. The run ends with the tree, so the fall itself is not in the report. Open the scenario in the simulator to see the robot go down in damping mode.

## 🔗 See also

- [demos/HumanoidWalk/README.md](../../demos/HumanoidWalk/README.md): the repositories, the observation and the action of the policy.
- [Humanoid serves coffee](humanoid-coffee.md): the same policy inside the skills of a PDDL plan.
- [Micro Duck](micro-duck.md): a smaller robot, a policy too, and a box to push.
- [The real-time core](../architecture/14-the-real-time-core.md): why a skill reports a lost sensor as a failure, not an exception.
