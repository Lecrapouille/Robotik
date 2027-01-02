# 📏 Measure and check the moves of an arm

[⏫ Guides](README.md)

An arm reaches its goal, and the scenario passes. Yet the arm can still shake, lag behind its plan, or ask its motors for more than they can give. This guide shows how to measure the acceleration, the jerk and the tracking error of the joints. It tells where to write a limit on them, and how to find the cause of a peak.

Read [Joint and linear moves](../concepts/06-joint-and-linear-moves.md) first: it explains the time law, the track mode and the feedforward that this guide measures. Start with two recordings from a C++ program. Then use the `pick_and_place` scenario to check a limit automatically.

## 🧪 Compare two moves

[FollowTrajectory](../examples/07-FollowTrajectory.cpp) plays the same path with two sets of limits and gains. From the repository root, use a Linux GCC debug build.

```bash
make robotik-example-trajectory
mkdir -p build/records
build/linux-gcc-debug/bin/robotik-example-trajectory build/records
```

Open `trajectory_soft.csv` and `trajectory_quick.csv` in `build/records`. Plot `acceleration_rad_s2` against `time_s` for both runs. The quicker run should finish earlier and reach a higher peak acceleration.

The presets change several settings together. To isolate one effect, copy the soft settings into the quick preset and change one value. Keep the preset names distinct.

| Change | Compare in the two recordings |
|---|---|
| Acceleration limit | Peak acceleration and duration |
| Jerk limit | How quickly acceleration rises at the start |
| Position gain `kp` | Gap between `reference_rad` and `angle_rad` |
| Damping gain `kd` | Oscillations as the arm reaches its target |

The program checks that the quick run finishes sooner with a larger peak acceleration. A single change may fail this check. Restore both presets after the experiment.

## 📐 The metrics

After each step, the runtime of each robot measures its joints (`MotionMonitor`, `RobotRuntime::motionMonitor`). It reads the measured speed of each joint, never the command. The acceleration is the change of the speed per second, and the jerk the change of the acceleration per second. Two differences make the noise of each contact larger, so a low-pass filter of 20 ms smooths both values. The tracking error is the distance between the planned position and the measured position. It counts only the joints in track mode: a `moveTo` is a jump of the target, not a planned move.

The mission publishes the largest values since the start of the run:

| Metric | Meaning | Unit |
|--------|---------|------|
| `motion.<robot>.max_acceleration` | largest acceleration of any joint | rad/s² (m/s² for a joint that slides) |
| `motion.<robot>.max_jerk` | largest jerk of any joint | rad/s³ (m/s³) |
| `motion.<robot>.max_tracking_error` | largest distance between plan and measure | rad (m) |
| `time` | duration of the run: the cycle time when the scenario does one cycle | s |

`<robot>` is the id of the robot in the world file: `robot` in PickAndPlace, `left` and `right` in DualArm. The maximum speed is not a metric yet; read it in the Joint plots panel (below).

## ✅ Write a limit in the scenario

A metric becomes a verdict in the `assertions:` of the scenario file, like any other value ([Assertions](../reference/04-scenario-file.md#-assertions)). Plugins publish values; scenarios judge them. No C++ change is necessary.

Experiment on the copy in `build/`, not on the source. Add three lines to `build/linux-gcc-debug/lib/robotik/plugins/PickAndPlace/scenarios/pick_and_place.scenario.yaml`:

```yaml
  assertions:
    - controller.success
    - (inside red_cube box)
    - (== (holding gripper) 0)
    - { condition: (== (collision_count robot) 0), phase: always }
    - (< motion.robot.max_tracking_error 0.02)
    - (< motion.robot.max_jerk 21)
    - (< motion.robot.max_jerk 18.75)
    - (< time 30)
```

Run the scenario:

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/PickAndPlace/scenarios/pick_and_place.scenario.yaml --trace
```

Each assertion prints the value it read:

```text
[PASS] (< motion.robot.max_tracking_error 0.02)  (motion.robot.max_tracking_error = 0.0109623)
[PASS] (< motion.robot.max_jerk 21)  (motion.robot.max_jerk = 19.9857)
[FAIL] (< motion.robot.max_jerk 18.75)  (motion.robot.max_jerk = 19.9857, expected < 18.75, at 8.03 s)
```

An assertion is also the way to read a metric once: write a condition that fails, and the line gives the value. The numbers of this guide were read this way.

The second jerk line fails, and it should not be kept. 18.75 rad/s³ is the jerk limit of joint6, and the plan uses all of it: a real arm goes a little over its plan. Keep a margin of about 10 % over the limit, or plan with a lower jerk. The [last section](#-find-the-cause-of-a-peak) shows how this case was explained.

Restore the copy when you are done:

```bash
cp demos/PickAndPlace/scenarios/pick_and_place.scenario.yaml build/linux-gcc-debug/lib/robotik/plugins/PickAndPlace/scenarios/
```

To keep a limit, write it in the source file under `demos/`, then run `make`.

## 🎚 Know the limits of the plan

The planner reads three limits per joint: speed, acceleration and jerk. The speed comes from the URDF file (`<limit velocity="3.0"/>`). A URDF file has no acceleration and no jerk. When they are missing, `limitsOf` derives cautious values from the speed. The acceleration is the speed divided by 0.4 s (`DEFAULT_RISE_TIME`), and the jerk is the acceleration divided by 0.4 s. With the jerk, the joint needs 0.8 s to reach its full speed.

| Joint of arm6 | Speed (URDF) | Acceleration = speed / 0.4 | Jerk = acceleration / 0.4 |
|---------------|--------------|----------------------------|---------------------------|
| joint5 | 2.8 rad/s | 7.0 rad/s² | 17.5 rad/s³ |
| joint6 | 3.0 rad/s | 7.5 rad/s² | 18.75 rad/s³ |

The console says which joints use these estimates, after the result of the run:

```text
         estimated acceleration and jerk: robot: joint1, joint2, joint3, joint4, joint5, joint6
```

Compare a metric with the limit of the joint that made it, not with one number for the whole arm. The `max_acceleration` of 7.17 rad/s² of pick_and_place looked too large; it came from joint6, under its limit of 7.5.

The skills ask Ruckig for a profile under these limits, through `planJointMove` and `planLinearMove`; Ruckig itself stays hidden behind them. `MoveJointsSkill`, `MoveTCPSkill` and `HomeSkill` use `limitsOf(joints, SKILL_SPEED_SCALE)`. `MoveLinearSkill` takes a `MotionLimits` of its own, for example a slower line:

```cpp
// Half of every joint limit, and a tool at 10 cm/s along the line.
robotik::MotionLimits limits = robotik::limitsOf(joints, 0.5);
limits.tool_speed = robotik::LinearVelocity(0.1);
robotik::MoveLinearSkill skill("", goal, limits);
```

To give the real values of a robot, write them in the `joints:` section of its entity in the world file ([world file](../reference/02-world-file.md#-entities)). [Size the motors of an arm](size-arm-motors.md) tells how to compute them.

## 📈 Look at the curves

The metrics give one number per run. To see when and where it happens, open the scenario in `robotik-sim`, press Play, and open the **Joint plots** panel (workspace Robot).

- Choose the quantity: position, velocity, acceleration, jerk, effort, position error or velocity error.
  An error is the reference of the joint loop minus the measure.
- Choose the joints. With one joint, red lines show its limits.
- Check **Reference** to draw the plan as a faded line of the same colour, on the position, velocity and acceleration plots.
- Press **Save CSV** to write `joints_<robot>.csv` in the current folder: the last 3000 samples, in SI units.
  It has one `time` column, then eight columns per joint: `<joint>.position`, `.velocity`, `.acceleration`, `.jerk`, `.effort`, `.reference_position`, `.reference_velocity`, `.reference_acceleration`.

The largest speed of a joint is the highest point of its velocity curve. The panel computes its jerk without the filter of `MotionMonitor`, so its curve is noisier than the metric.

## 🔍 Find the cause of a peak

A peak has one of three causes. The plan asks for it, the joint loop does not follow the plan, or the world pushes the arm (a contact, a grasp). Find the joint and the instant first, then compare the measure with the plan at that instant.

1. Find the joint and the time of the peak.
   In the Joint plots panel, plot the quantity for all the joints and find the highest point.
   Without the simulator, save the CSV and look for the largest value of the column.
2. Find the skill that ran at that time.
   Run with `--trace`: each line gives the start time and the duration of a skill.

   ```text
     0.03 s  Approach(red_cube)  SUCCEEDED  (1.84 s)
     1.88 s  Reach(red_cube)  SUCCEEDED  (1.08 s)
   ```

3. Compare the plan with the measure.
   Plot the acceleration of the joint with **Reference** checked.
   The jerk of the plan is the slope of the reference acceleration.
4. Decide with this table:

| What you see | Cause | What to do |
|--------------|-------|------------|
| The slope of the reference is above the limit | the plan | report a bug of the planner, with the scenario |
| The slope of the reference is at the limit, and the measure goes a little over it | the plan uses all of its limit | keep a margin in the assertion, or lower the limit (`limitsOf(joints, 0.9)`) |
| The measure is late on the reference during the whole move | the joint loop: no feedforward, gains too low, effort limit reached | look at the effort plot: is it at its red line? |
| A short peak with no change of the reference | the world: a contact, a grasp, a release | look at the trace: which skill touched an object at that time? |
| The peak is at the start of a move that follows a blend | the blend | see [Blending](../concepts/06-joint-and-linear-moves.md#-blending-do-not-stop-at-every-waypoint) |

### 🧪 The pick_and_place case

The first measures of pick_and_place gave these values:

| Metric | First measure | After the feedforward |
|--------|---------------|-----------------------|
| `time` | 8.9 s | 8.03 s |
| `max_acceleration` | 7.17 rad/s² | 7.05 rad/s² |
| `max_jerk` | 25.1 rad/s³ | 20.0 rad/s³ |
| `max_tracking_error` | 0.042 rad | 0.011 rad |

The acceleration came from joint6 at 0.45 s, in the first Approach: the plan, under the limit of 7.5 rad/s².

The jerk of 25.1 came from joint5 at the end of the first Approach, and from joint1 at the end of Transit. The measure was late on the plan during the whole move: joint1 was 0.042 rad late at 1.1 rad/s. At the stop, the joint caught up with its plan, and that gave the peak. The joint loop was a plain PD: it pushed only when the joint was already late. The [feedforward](../concepts/06-joint-and-linear-moves.md#-feedforward-give-the-effort-before-the-error) removed most of the delay.

The jerk of 20.0 that remains is on joint6 at 1.83 s, at the end of the first Approach. There, the reference acceleration goes down by 0.1875 every 10 ms: 18.75 rad/s³, the limit of joint6. The measure goes 6 % over it during about 40 ms, and no other joint changes its phase at that time. This is the second row of the table: the plan uses all of its limit.

The values were read with temporary prints in `MotionMonitor::update` at each new maximum: the joint, the time, the measure and the reference. The Joint plots panel shows the same values without a change of the code.

## 🚧 Limits

- The maximum speed is not a metric; read it in the Joint plots panel.
- The metrics give the largest value of the run, not the time of the peak.
- The tracking error counts only the joints in track mode.
- Without a `joints:` section in the world file, the acceleration and the jerk of the joints are estimates from the speed.

## 🔗 See also

- [Joint and linear moves](../concepts/06-joint-and-linear-moves.md): the time law, the track mode, the feedforward and the gravity compensation.
- [Scenario file](../reference/04-scenario-file.md#-assertions): the assertions and the list of metrics.
- [Write a good demo](write-a-good-demo.md): assertions that answer one question.
