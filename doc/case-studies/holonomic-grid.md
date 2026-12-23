# 🧭 Holonomic grid

[⏫ Case studies](README.md)

A warehouse robot must go to a crossing of a floor grid and stop there with a given heading. A robot with two wheels must turn before it changes its direction. A **holonomic** base can move in any direction without a turn first: it has Mecanum wheels (four wheels with small rollers at 45°) or omni wheels (three wheels with rollers at 90°, the "Kiwi" layout). The demo asks: can one controller drive both layouts with only a table of wheels, find where it is with its wheels and the lines of the floor, and stay on the lines within 1 cm? A third scenario puts a six-axis arm on the Mecanum base, to show what RobotIK can and cannot do with a robot on another robot today.

![The Mecanum base with its arm on the floor grid at 5 s. The orange square marks the goal; the floor camera inset shows the line under the robot.](images/holonomic-grid.png)

## ▶ Watch it

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/LineFollower/scenarios/grid_mecanum_arm.scenario.yaml
```

```text
[PASS] controller.success  (controller.success = 1)
[PASS] (< grid.distance 0.01)  (grid.distance = 0.00196326)
[PASS] (< grid.heading_error 0.01)  (grid.heading_error = 0.000191555)
[PASS] (< grid.cross_track_max 0.01)  (grid.cross_track_max = 0.00252057)
[PASS] (< grid.estimate_error_max 0.03)  (grid.estimate_error_max = 0.0231257)
[PASS] (< grid.mount_error_max 0.00001)  (grid.mount_error_max = 0)
[PASS] (< grid.mount_yaw_max 0.00001)  (grid.mount_yaw_max = 0)
[PASS] default                  seed=0      controller succeeded at 8.96 s (localization plugin)  time=8.96
```

The other two scenarios are `grid_mecanum` (four Mecanum wheels, no arm) and `grid_kiwi` (three omni wheels). In the simulator, open **Demos → Line follower** and choose a grid scenario. The orange square on the floor marks the goal, and its small tab points in the goal heading.

## 🖱 Choose the goal in the simulator

The **Grid goal** panel shows the 25 crossings as buttons, with +Y at the top. Click a button to send the base to that crossing, and click a radio button to choose the heading. `[ * ]` marks the goal that the base drives to; `[ > ]` marks the next goal.

The base does not leave the lines to reach a new goal. It takes the new goal when it stands on a crossing: at once if it is stopped or turns in place, else at the end of its row. When the run has ended, press **Replay** (Ctrl+R): the base starts again from (0, 0) and drives to the last goal that you chose.

## 🔍 How it works

The scenario gives the goal in its `parameters:`: `column` and `row` (integers from -2 to 2, one cell is 1 m) and `heading_deg` (0 faces +X, 90 faces +Y). A value outside the grid is a load error. The base turns in place to the heading, follows its row to the column of the goal, then follows the column to the row of the goal.

The controller computes a velocity in the world: along the line towards the goal, and across the line back to it. It turns this velocity into the frame of the body, then into one speed per wheel with a table. Each wheel $i$ has three numbers: how much of its rim speed comes from the forward speed $v_x$, from the side speed $v_y$ and from the rotation speed $\omega$:

```math
r \, \dot\theta_i = a_i \, v_x + b_i \, v_y + c_i \, \omega
```

$r$ is the rolling radius of the wheel (0.1 m), $\dot\theta_i$ the speed of the wheel in rad/s, $a_i$ and $b_i$ have no unit, and $c_i$ is in metres. $c_i$ comes from the point $(x_i, y_i)$ where the wheel touches the floor: $c_i = b_i \, x_i - a_i \, y_i$. For a Mecanum base in the X layout, $a_i = 1$, $b_i = \pm 1$ and $c_i = \pm (L + W)$, with $L$ the half length (0.22 m) and $W$ the half track (0.25 m): the front left wheel turns at $(v_x - v_y - 0.47\,\omega)/r$. For the Kiwi base, the wheels are at 0°, 120° and 240° and roll along the circle of radius 0.30 m: $(a_i, b_i)$ is the direction of that roll and $c_i = 0.30$.

The core class `robotik::WheelLayout` (`RobotIK/Common/Mobility/WheelLayout.hpp`) holds this table. The robot file of the pack declares the wheels of each base as one actuator, `drive`, of type [`mobile_base`](../reference/02-world-file.md#-sensors-and-actuators), with the sizes of the URDF:

```yaml
drive:
  type: mobile_base
  kinematics: kiwi
  radius: 0.1
  distance: 0.30
  joints: [front_joint, rear_left_joint, rear_right_joint]
```

The logic of `Grid.cpp` does not know which base it drives. It gives the velocity of the base to the actuator (`robotik::MobileBase`), which finds the speed of each wheel:

```cpp
m_drive->drive({ LinearVelocity(forward),
                 LinearVelocity(lateral),
                 AngularVelocity(turn) });
```

The same table, read the other way, gives the velocity of the base from the measured wheel speeds (the odometry). Four wheels give four equations for three unknowns, so `toBaseVelocity` solves them in the least squares sense, with a matrix computed once at load. When a wheel slips or is blocked, the result is the motion that agrees best with all the wheels. The line follower uses the same class for its two wheels. A normal wheel also cannot slide sideways: this extra equation is why a differential drive cannot move sideways.

The cell moves the base with the kinematic backend of the core, `KinematicBase` ([Locomotion](../reference/04-scenario-file.md#-locomotion) `kinematic`, the default): each wheel follows its command with a delay of 50 ms, and the base moves as the wheels say, without slip. No physics engine runs. At each run the seed makes the real wheels differ from the robot file: each radius by up to 2 %. The robot does not know it: it commands and estimates with the robot file.

The robot finds where it is in two parts, and the controller reads only the result. The scenarios ask for `localization: plugin` ([Localization](../reference/04-scenario-file.md#-localization)), so `Robot::getBase` gives this estimate, not the true pose.

1. The odometry (`robotik::WheelOdometry`) adds at each period the small move that the wheels measure (`MobileBase::getVelocity`). Its error grows by about 2 cm per metre, because the wheels are not the size of the file.
2. A camera under the chassis (`floor_camera`, 48 × 48 pixels) sees about 16 cm of floor. Each dark pixel is put on the floor from the estimated pose. The lines of the map are at whole metres, so the dark pixels must fall on them. Their mean distance to the line gives the error across it, and their slope gives the error of the heading. The logic removes half of the error at each picture (`lineFix` in `Grid.cpp`). Along a row, the robot learns its position along the row only when it crosses a column.

The logic writes the estimate with `RobotRuntime::estimateBase`. The controller then drives the base along the line to the goal and back to the line across it. While it turns in place, it holds the crossing: wheels of unequal sizes push the base aside as it turns. It stops when the base stays within 2 mm of the goal, slower than 1 cm/s, during 10 periods.

The assertions ask for a base less than 1 cm from the goal, with a heading error below 0.01 rad, that never went more than 1 cm from the line it follows (`grid.cross_track_max`: its row, then the column of the goal). `grid.estimate_error_max` is the largest distance between the estimate and the truth: below 3 cm.

## 🦾 An arm on a mobile base

RobotIK has no way to fix a robot on a link of another robot. The `attach:` block of a world file mounts a tool on a robot, not a robot on a robot. Each robot keeps its own base pose, its own kinematics (Pinocchio) and its own backend. So the `grid_mecanum_arm` world declares two robots, `base` and `arm`, and the logic gives the arm a backend, `MountedArm`, that copies the pose of the base, 0.12 m higher, after each step. `RobotTeam` writes the commands of all the robots before it reads any of them, so the arm gets the new pose of the base in the same step, whatever the order of the robots. The assertions `grid.mount_error_max` and `grid.mount_yaw_max` check that the arm stays on the deck.

This copy is enough to draw the arm on the moving base and to give its skills a correct world pose of its flange. It is not a real mobile manipulator:

- The joints of the arm do not move: `MountedArm` reads no command and measures no joint. An arm that works needs a backend that also servoes its joints (a MuJoCo arm with its base moved by hand, or a kinematic joint loop).
- The arm and the base do not push on each other: no reaction force, no tilt of the base when the arm reaches far.
- No planner or inverse kinematics sees the base and the arm as one chain: a whole-body motion (the base moves so that the arm reaches) is not possible.
- MuJoCo knows two separate robots. With MuJoCo, a `weld` between the two bodies is needed, else the arm falls off.

The fix belongs in the core: an `attach:` of a robot on a link of another robot, read by the cell (order of the steps), the kinematics (one chain, or a parent frame) and MuJoCo (one model). It is future work.

## 🧪 Try this

Change the goal of `grid_mecanum` on the copy in `build/` to the far corner, with the robot facing back:

```yaml
  parameters: { column: -2, row: -2, heading_deg: 180 }
```

```text
[PASS] (< grid.distance 0.01)  (grid.distance = 0.00179597)
[PASS] (< grid.heading_error 0.01)  (grid.heading_error = 0.000589942)
[PASS] (< grid.cross_track_max 0.01)  (grid.cross_track_max = 0.00257857)
[PASS] (< grid.estimate_error_max 0.03)  (grid.estimate_error_max = 0.0122763)
[PASS] default                  seed=0      controller succeeded at 12.01 s (localization plugin)  time=12.01
```

The run needs 12 s instead of 7 s: a half turn and 4 m of lines. Now give a column outside the grid, `column: 3`. The scenario does not load:

```text
grid column and row must be integers from -2 to 2
```

Then restore the goal and disable the floor camera from the start, with a [fault](../guides/recover-from-a-fault.md) before `timeout:`:

```yaml
  faults:
    - { at: 0.0, resource: floor_camera, action: disable }
```

```text
[PASS] controller.success  (controller.success = 1)
[FAIL] (< grid.distance 0.01)  (grid.distance = 0.0118441)
[FAIL] (< grid.heading_error 0.01)  (grid.heading_error = 0.010542)
[FAIL] (< grid.cross_track_max 0.01)  (grid.cross_track_max = 0.0231755)
[PASS] (< grid.estimate_error_max 0.03)  (grid.estimate_error_max = 0.0256704)
[FAIL] default                  seed=0      controller succeeded at 7.48 s (localization plugin)  time=7.48
```

The controller believes that it has arrived, but only the odometry is left, and it drifted: the base stops 1.2 cm from the goal and went 2.3 cm away from its line. With the camera off, no seed from 1 to 10 passes on any of the three grids.

Restore the copy afterwards with `cp demos/LineFollower/scenarios/grid_mecanum.scenario.yaml build/linux-gcc-debug/lib/robotik/plugins/LineFollower/scenarios/`.

## 🚧 Limits

By default the wheels have no physics. `KinematicBase` moves the base with the equations of the table, without slip, and no physics engine runs. A pass of the assertions then says that the table and the controller agree. It does not say that the wheels could push a real chassis: a wheel lifted from the floor, a slippery floor or a wall in the path changes nothing.

With `physics.locomotion: dynamic`, MuJoCo rolls the base on free rollers that it builds from the wheel table ([Locomotion](../reference/04-scenario-file.md#-locomotion)). Masses, slip and contacts then act. Both grids pass: `grid_mecanum` in 7.9 s and `grid_kiwi` in 9.7 s. The 45 degree rollers of the Mecanum wheels lose about 4 % when the base goes sideways, so the estimate of the robot is up to 3.2 cm off before a line brings it back (0.5 cm at `kinematic`). The scenario accepts 4 cm. The omni wheels of the Kiwi base lose less: 1.3 cm. The tests of `tests/Scenario/TestLocomotion.cpp` drive the Mecanum base on ice, on a stand with its wheels in the air, into a wall and with a load of 20 kg. The arm of `grid_mecanum_arm` still needs a kinematic level: the arm is not fixed to the base in MuJoCo.

At the kinematic levels, the only error of the wheels is their size, fixed for a run. At `dynamic`, the wheels have the size of the URDF, so all the seeds give the same run on a grid. The encoders have no noise, and the delay of the wheels is the same for every run. The localization assumes that its error stays below half a metre (each dark pixel goes to the nearest line) and it does not know where it starts: the logic gives it the start pose. The controller follows the lines with two fixed laws; a trajectory follower shared with the line follower is future work.

The experiment `mobility_baseline` runs the line follower with five seeds and the three grids, with two far corners. Run it before and after a change of the locomotion code: all 30 runs must pass.

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/LineFollower/experiments/mobility_baseline.experiment.yaml
```

```text
mobility_baseline: 30/30 runs passed
```

The experiment `locomotion_levels` plays the line follower and two grids at the levels `ideal`, `kinematic` and `dynamic`, with the same seeds. At `ideal` and `kinematic` the seeds give the same wrong wheel sizes. Its `truth` cases keep the localization out of the comparison. All 75 runs pass. The grids are about 0.3 s slower at `ideal` (7.7 to 7.9 s against 7.3 to 7.5 s for `grid_mecanum`). The controller is proportional: at `ideal` the distance to the goal falls as $e^{-3t}$. At `kinematic`, the delay of the wheels adds a second pole: the loop has the poles $-3.7$ and $-16.3$ s⁻¹, and the slower one is faster than $-3$. So a delay that is small against the time of the controller makes the end of the approach shorter.

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/LineFollower/experiments/locomotion_levels.experiment.yaml
```

```text
locomotion_levels: 75/75 runs passed
```

The wheel geometry is written twice, in the URDF of the pack `robotik.robots.generic.holonomic` and in the sizes of `mobile.robot.yaml`: change both together. At `dynamic`, a wheel joint more than 1 cm from its place in the robot file, or one that turns the other way, stops the start with its name. The scenarios are in the LineFollower plugin, which needs OpenCV at build time, even if the grid uses none of it.

## 📁 Files

`data/packs/robotik.robots.generic.holonomic/`: `mecanum.urdf`, `kiwi.urdf` (the bodies with their masses and the collision shape of the chassis, the wheels and their rollers, drawn only) and `mobile.robot.yaml` (`mecanum_base`, `kiwi_base` and their actuator `drive`). `demos/LineFollower/`: `worlds/grid_*.world.yaml`, `scenarios/grid_*.scenario.yaml`, `src/Grid.hpp`, `src/Grid.cpp` (the logic, the localization on the lines, the floor camera), the panel **Grid goal** in `src/Plugin.cpp`, and `experiments/mobility_baseline.experiment.yaml`.

## 🔗 See also

- [Line follower](line-follower.md): the same floor camera on a robot with two wheels, with AprilTags and a drifting odometry.
- [Backends](../architecture/07-backends.md): what a backend such as `KinematicBase` must do.
