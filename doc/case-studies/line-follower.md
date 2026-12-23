# 🛣 Line follower

[⏫ Case studies](README.md)

A small robot with two wheels must drive one lap on a line painted on the floor. It has a camera that looks down, and its wheels count their turns (the odometry). The odometry lies a little more at every metre: the simulation makes it drift on purpose, because a perfect odometry would prove nothing about localisation. AprilTags glued on the floor tell the robot where it really is, and the robot corrects its estimate each time it sees one. [Video](https://youtu.be/T0Oop_cmlPw?si=UKg83e5xunciYAZ1).

![The two-wheel robot on its track, with the AprilTags on the floor, at 12 s.](images/line-follower.png)

## ▶ Watch it

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/LineFollower/scenarios/line_follower.scenario.yaml --seed 4 --trace
```

With the seed 4, the robot loses its line once:

```text
  0 s  Localize  SUCCEEDED  (1.02 s)
  1.03 s  ReachLine  SUCCEEDED  (5.66 s)
  6.7 s  FollowLine  FAILED (failed: line_lost)  the line is not seen for 4 s  (4 s)
  10.72 s  ReachLine  SUCCEEDED  (3.88 s)
  14.61 s  FollowLine  SUCCEEDED  (30.41 s)
[PASS] controller.success  (controller.success = 1)
[PASS] (< time 150)  (time = 45.04)
[PASS] (< cross_track.max 0.08)  (cross_track.max = 0.0610426)
[PASS] (>= laps 1)  (laps = 1.00008)
```

`FollowLine` fails with its reason (`line_lost`), and the tree does not give up: it finds the line again with `ReachLine`, then follows it to the end of the lap. To watch the robot, open the simulator (**Demos → Line follower**). The **Cameras** panel shows what the robot sees, with the tags and the line it detects; the **Line follower** panel gives the estimate against the truth.

## 🔍 How it works

![Camera, perception, localisation, controller, differential robot.](images/line-follower-chain.svg)

The tree is `Localize`, then `UntilSuccess` (3 attempts) of `ReachLine` and `FollowLine`. A failure of `FollowLine` costs one attempt, not the run. The assertions ask for one lap (`(>= laps 1)`), a robot that never goes more than 8 cm from the line (`(< cross_track.max 0.08)`), and a lap in less than 150 s.

The drift comes from the simulated wheels. The wheels are a [mobile base](../reference/02-world-file.md#-sensors-and-actuators) actuator (`type: mobile_base` in `robotik.robots.generic.diffdrive.diff_drive_base`), and the cell moves the robot from their speeds with a kinematic backend (`KinematicBase`, [Locomotion](../reference/04-scenario-file.md#-locomotion) `kinematic`, the default). At each run the seed makes the real wheels differ from the robot file: the radius by up to 3 %, the distance between the wheels by up to 5 %. The skills command the wheels and integrate the odometry with the robot file, so the estimate moves away from the truth. The odometry is `robotik::WheelOdometry`, and a tag replaces its pose with a fix. The logic writes the estimate with `RobotRuntime::estimateBase`, and the scenario asks for `localization: plugin` ([Localization](../reference/04-scenario-file.md#-localization)): `Robot::getBase` gives this estimate, not the truth.

`robotik-demo-line-follower` runs the same scenario without a window and draws the map: the truth in green, the estimate in red. The gap between the two curves is the error of the estimate: the odometry makes it grow, and the tags make it small again.

```bash
./build/linux-gcc-debug/bin/robotik-demo-line-follower --seed 4 --laps 1 --save map.png
```

## 🧪 Try this

Run the scenario with other seeds. Each seed gives another drift of the odometry:

```bash
for s in 1 2 3 4; do ./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/LineFollower/scenarios/line_follower.scenario.yaml --seed $s | grep seed=; done
```

```text
[PASS] default                  seed=1      controller succeeded at 31.7 s (localization plugin)  time=31.7
[PASS] default                  seed=2      controller succeeded at 33.37 s (localization plugin)  time=33.37
[PASS] default                  seed=3      controller succeeded at 32.65 s (localization plugin)  time=32.65
[PASS] default                  seed=4      controller succeeded at 45.04 s (localization plugin)  time=45.04
```

Three seeds finish in about 32 s. The seed 4 loses the line and needs 13 s more. All four pass: the retry of the tree makes the robot survive a bad drift. Change `attempts: 3` to `attempts: 1` in `scenarios/line_follower.bt.yaml` (on the copy in `build/`) and look at which seed fails.

## 🚧 Limits

The plugin needs OpenCV (the `core` and `imgproc` modules only) and AprilTag at build time. The picture of the camera does not come from the 3D renderer: a camera of the plugin (`FloorCamera`) casts the ray of each pixel onto a flat map of the floor. So the detectors run headless too, without a GPU, but the picture has no light, no shadow and no blur.

With `physics.locomotion: dynamic`, MuJoCo rolls the two wheels on the floor, and the ball under the front slides (`casters: [caster_wheel]` in the robot file). The wheels then have the size of the URDF, so the seed no longer changes them: the errors come from slip. The five seeds of `locomotion_levels` pass. Seeds 1, 2, 3 and 5 take 32.4 to 33.1 s. Seed 4 takes 124.9 s: its first `FollowLine` fails after 90 s ("the laps take three times too long"), then the second attempt does the lap in 30.3 s.

## 📁 Files

`demos/LineFollower/`: `worlds/` (the track and its tags), `scenarios/line_follower.scenario.yaml` and `line_follower.bt.yaml`, `src/` (the line and tag detectors, the localisation, the skills, the program `robotik-demo-line-follower`).

## 🔗 See also

- [Holonomic grid](holonomic-grid.md): the same floor camera under Mecanum and Kiwi bases, in the same plugin.
- [Truth and belief](../architecture/10-truth-and-belief.md): what the robot knows, against what is true.
- [Skills, the scheduler and behavior trees](../concepts/07-skills-and-behavior-trees.md): why a failure of a skill is not the end of the run.
